//
// Created by darren on 2024/9/23.
//
#include <map>
#include <iostream>
#include <Eigen/Dense>
#include <sophus/so3.hpp>
#include "ceres/ceres.h"
#include <opencv2/core/core.hpp>
#include <chrono>

// 1. ceres写Jacobian要怎么写
// 2. ceres的增量如果不是默认的直接增，怎么办？LocalParameterization
// 3. eigen的map很好用
// 4. J*JT有时候乘上sigma^2(-1)，sigma^2(-1)是可以变为AAT的，所以每次的J和err都是要乘A或者AT的
// 5. sophus传递取.data()是四元数，比如待优化量是位置3维+姿态3维，残差2维，所以J是6*4，但有效的（用等效旋转矢量算）是6*3，所以乘上一个尾巴为0的I阵再用



// 不是像slambook2中自定义结构体或者类，然后在AddResidualBlock的第一个参数里进行：
// problem.AddResidualBlock( new ceres::AutoDiffCostFunction<CURVE_FITTING_COST, 1, 3>(new CURVE_FITTING_COST(x_data[i], y_data[i])),
//   nullptr,            // 核函数，损失函数
//   abc                 // 待估计参数
// );
// 而是直接写一个类，然后继承SizedCostFunction，重写Evaluate函数
class CrossProdAnalytic : public ceres::SizedCostFunction<2,2,2>{ // 残差维度2，待优化参数维度2和2
public:
    CrossProdAnalytic(const double &x, const Eigen::Vector2d &y) : x_(x), res_(y) {}
    virtual ~CrossProdAnalytic() {}
    virtual bool Evaluate(double const* const* parameters,
                          double* residuals,
                          double** jacobians) const {
        Eigen::Map<const Eigen::Vector2d> t0(parameters[0]);
        Eigen::Map<const Eigen::Vector2d> t1(parameters[1]);

        double a1, a2, b1, b2;
        a1 = t0(0); a2 = t0(1);
        b1 = t1(0); b2 = t1(1);

        Eigen::Map<Eigen::Vector2d> res_vec(residuals);
        res_vec(0) = res_(0) - a1*(1.0+exp(-a2*x_)) - b1*(1.0+exp(-b2*x_));
        res_vec(1) = res_(0) - a1*(1.0+exp(-a2*x_)) + b1*(1.0+exp(-b2*x_));

        if (jacobians) {
            if (jacobians[0]) {
                // err是2维，待优化量parameters是4维，所以jacobians是2x4
                // jacobians[0]对应residuals[0]，jacobians[1]对应residuals[1]
                Eigen::Map<Eigen::Matrix<double, 2, 2, Eigen::RowMajor>> Jt0(jacobians[0]);
                Jt0 << -(1.0+exp(-a2*x_)), a1*x_*exp(-a2*x_),
                       -(1.0+exp(-a2*x_)), a1*x_*exp(-a2*x_);
            }
            if (jacobians[1]) {
                Eigen::Map<Eigen::Matrix<double, 2, 2, Eigen::RowMajor>> Jt1(jacobians[1]);
                Jt1 << -(1.0+exp(-b2*x_)), b1*x_*exp(-b2*x_),
                        (1.0+exp(-b2*x_)), -b1*x_*exp(-b2*x_);
            }
        }
        return true;
    }
private:
    const double x_;
    const Eigen::Vector2d res_;
};


int main() {
    // 原始向量
    std::vector<Eigen::Vector2d> Vec, VecEst;
    Vec.emplace_back(1,2); VecEst.emplace_back(0,1);
    Vec.emplace_back(4,5); VecEst.emplace_back(7,0);
    Vec.emplace_back(7,8); VecEst.emplace_back(9,7);
    Vec.emplace_back(10,11); VecEst.emplace_back(5,5);

    double a1, a2, b1, b2;
    std::vector<std::pair<Eigen::Vector2d,std::pair<int, int>>> VecObzv;
    std::vector<double> xObz;
    for (int loop = 1; loop < 200; ++loop) {
        for (size_t i = 0; i < Vec.size(); ++i) {
            for (size_t j = 0; j < Vec.size(); ++j) {
                if (i != j) {
                    cv::RNG rng;
                    a1 = Vec[i](0); a2 = Vec[i](1);
                    b1 = Vec[j](0); b2 = Vec[j](1);
                    double x = 1.0/loop;
                    // 减小噪声标准差
                    Eigen::Vector2d result;
                    result(0) = a1*(1.0+exp(-a2*x)) + b1*(1.0+exp(-b2*x)) + rng.gaussian(0.1);
                    result(1) = a1*(1.0+exp(-a2*x)) - b1*(1.0+exp(-b2*x)) + rng.gaussian(0.1);
                    xObz.push_back(x);
                    // 每次push_back的类型是std::pair<Eigen::Vector2d,std::pair<int, int>>
                    VecObzv.push_back({result, {i, j}});
                }
            }
        }
    }

    // 构建优化问题
    ceres::Problem problem;
    // 添加约束
    for (int i = 0; i< VecObzv.size(); ++i) {
        int vecIdxi = VecObzv[i].second.first;
        int vecIdxj = VecObzv[i].second.second;
        problem.AddResidualBlock(
                new CrossProdAnalytic(xObz[i], VecObzv[i].first),
                new ceres::HuberLoss(0.1),  // 添加Huber核函数
                VecEst[vecIdxi].data(),
                VecEst[vecIdxj].data()
        );
    }

    // 设置求解器参数
    ceres::Solver::Options options;
    options.minimizer_progress_to_stdout = true;
    options.max_num_iterations = 50;
    options.function_tolerance = 1e-10;
    options.parameter_tolerance = 1e-10;
    options.linear_solver_type = ceres::DENSE_QR;

    // 求解
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    // 输出结果
    std::cout << summary.FullReport() << "\n";
    std::cout << "Original vectors:\n";
    for (const auto& vec : Vec) {
        std::cout << vec.transpose() << "\n";
    }
    std::cout << "\nEstimated vectors:\n";
    for (const auto& vec : VecEst) {
        std::cout << vec.transpose() << "\n";
    }
    // 计算误差
    std::cout << "\nErrors:\n";
    for (size_t i = 0; i < Vec.size(); ++i) {
        double error = (Vec[i] - VecEst[i]).norm();
        std::cout << "Vector " << i << " error: " << error << "\n";
    }

    return 0;
}