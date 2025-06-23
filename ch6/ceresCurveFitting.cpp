//
// Created by xiang on 18-11-19.
//

/*******************************************************************************************/
/*
思路：
    自定义CURVE_FITTING_COST结构体，
成员是观测值_y及其他重要变量，通过构造函数赋值
重载()，接受的参数是待优化参数、残差，其中完成残差的计算，即算出估计值exp(ax^2+bx+c)，残差是观测值_y和估计值的差
    构建最小二乘问题ceres::Problem problem
有多少对估计-观测，即多少个误差项，就problem.AddResidualBlock多少次，
参数之一是ceres::CostFunction，即new ceres::AutoDiffCostFunction<CURVE_FITTING_COST, 1, 3>( new CURVE_FITTING_COST(x_data[i], y_data[i]) )
参数之二是核函数，损失函数
参数之三是待优化参数
    配置ceres剩下的优化方法
*/
/*******************************************************************************************/
#include <iostream>
#include <opencv2/core/core.hpp>
#include <ceres/ceres.h>
#include <chrono>

using namespace std;

// 代价函数的计算模型
struct CURVE_FITTING_COST {
  // 构造函数接收两个参数 x 和 y，并将它们存储为结构体的成员 _x 和 _y
  CURVE_FITTING_COST(double x, double y) : _x(x), _y(y) {}

  template<typename T>
  // ()重载，使得 CURVE_FITTING_COST 对象可以像函数一样被调用
  bool operator()(const T *const abc, T *residual) const {
    // 残差的计算。即使你只有一个残差值要计算，Ceres Solver 仍然要求你将其存储在数组中，因此用residual[0]
    residual[0] = T(_y) - ceres::exp(abc[0] * T(_x) * T(_x) + abc[1] * T(_x) + abc[2]); // y-exp(ax^2+bx+c)
    
    // jacobian输入好像不是这么用，以后自己再试试
    // 自动求导只能用结构体，自定义求导都用类
    // if (jacobian != nullptr && jacobian[0] != nullptr) {
    //   jacobian[0][0] = - T(_x) * T(_x) * ceres::exp(abc[0] * T(_x) * T(_x) + abc[1] * T(_x) + abc[2]);  // 对a的导数
    //   jacobian[0][1] = - T(_x) * ceres::exp(abc[0] * T(_x) * T(_x) + abc[1] * T(_x) + abc[2]);          // 对b的导数
    //   jacobian[0][2] = - ceres::exp(abc[0] * T(_x) * T(_x) + abc[1] * T(_x) + abc[2]);                  // 对c的导数
    // }

    return true;
  }

  // 如果参数不以数组形式写，而是abc分开，则
  // bool operator()(const T *const a, const T *const b, const T *const c, T *residual) const {
  //   residual[0] = T(_y) - ceres::exp(a[0] * T(_x) * T(_x) + b[0] * T(_x) + c[0]); // y-exp(ax^2+bx+c)
  // }
  
  const double _x, _y;    // x,y成员变量
};

int main(int argc, char **argv) {
  double ar = 1.0, br = 2.0, cr = 1.0;         // 真实参数值
  double ae = 2.0, be = -1.0, ce = 5.0;        // 估计参数值
  int N = 100;                                 // 数据点
  double w_sigma = 1.0;                        // 噪声Sigma值
  double inv_sigma = 1.0 / w_sigma;
  cv::RNG rng;                                 // OpenCV随机数产生器

  vector<double> x_data, y_data;      // 数据
  for (int i = 0; i < N; i++) {
    double x = i / 100.0;
    x_data.push_back(x);
    y_data.push_back(exp(ar * x * x + br * x + cr) + rng.gaussian(w_sigma * w_sigma));
  }

  double abc[3] = {ae, be, ce};

  // 构建最小二乘问题
  ceres::Problem problem;
  for (int i = 0; i < N; i++) {
    problem.AddResidualBlock(     // 向问题中添加误差项
      // 使用自动求导，模板参数：误差类型，输出维度，输入维度，维数要与前面struct中一致
      // 1是因为residual[0]，3是因为abc
      new ceres::AutoDiffCostFunction<CURVE_FITTING_COST, 1, 3>(
        new CURVE_FITTING_COST(x_data[i], y_data[i])
      ),
      nullptr,            // 核函数，损失函数
      abc                 // 待估计参数
    );
  }
  // 如果参数不以数组形式写，而是abc分开，则
  // problem.AddResidualBlock(
  // new ceres::AutoDiffCostFunction<CURVE_FITTING_COST, 1, 1, 1, 1>(
  //     new CURVE_FITTING_COST(x_data[i], y_data[i])
  //   ),
  //   nullptr,
  //   &a,&b,&c // 用&是因为不是数组指针而是变量，所以要用引用
  // );

  // 注：以上是构建了多个代价项（误差项）的过程，构建的误差项是new CURVE_FITTING_COST(x_data[i], y_data[i])，适用于动态大数据时
  // 也可以构建多个代价项（误差项），适用于提前准备好的静态小数据
  // std::vector<CURVE_FITTING_COST> cost_terms;
  // cost_terms.push_back(CURVE_FITTING_COST(1.0, 2.718));
  // cost_terms.push_back(CURVE_FITTING_COST(2.0, 7.389));
  // cost_terms.push_back(CURVE_FITTING_COST(3.0, 20.085));
  // for(auto& cost_term: cost_terms) {
  //   problem.AddResidualBlock(
  //     new ceres::AutoDiffCostFunction<CURVE_FITTING_COST, 1, 3>( cost_term ),
  //     nullptr,
  //     abc
  //   );
  // }

  // 配置求解器
  ceres::Solver::Options options;     // ceres这里有很多配置项可以填
  options.linear_solver_type = ceres::DENSE_NORMAL_CHOLESKY;  // ceres增量方程如何求解
  // options.linear_solver_type = ceres::DENSE_QR; // ceres增量方程也可以用QR求解
  // options.linear_solver_type = ceres::LinearSolverType::SPARSE_SCHUR; // ceres增量方程也可以用Schur求解，会先对部分变量边缘化，以加速求解问题
  options.minimizer_progress_to_stdout = true;   // ceres迭代输出到cout
  ceres::Solver::Summary summary;                // ceres优化信息

  chrono::steady_clock::time_point t1 = chrono::steady_clock::now();

  ceres::Solve(options, &problem, &summary);  // ceres开始优化
  
  chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
  chrono::duration<double> time_used = chrono::duration_cast<chrono::duration<double>>(t2 - t1);
  cout << "solve time cost = " << time_used.count() << " seconds. " << endl;

  cout << summary.BriefReport() << endl; // ceres输出结果

  cout << "estimated a,b,c = ";
  for (auto a:abc) cout << a << " ";
  cout << endl;

  return 0;
}