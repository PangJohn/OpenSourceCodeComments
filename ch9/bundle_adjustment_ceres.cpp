#include <iostream>
#include <ceres/ceres.h>
#include "common.h"
#include "SnavelyReprojectionError.h"

/*******************************************************************************************/
/*
思路：
    自定义SnavelyReprojectionError类，
成员是观测值observed_x和observed_y，代表观测到的像素点，通过构造函数赋值
重载()，接受的参数是待优化参数camera和point、残差，其中完成残差的计算，即算出估计值CamProjectionWithDistortion()，残差是观测值observed_x/y和估计值的差
其中的CamProjectionWithDistortion()算估计值是输入待优化参数camera和point，由BA原理算出像素坐标
Create函数比较好玩，用来方便的new ceres::AutoDiffCostFunction，直接作为problem.AddResidualBlock的第一个参数ceres::CostFunction就好
    构建最小二乘问题ceres::Problem problem
有多少对估计-观测，即多少个误差项，就problem.AddResidualBlock多少次，
参数之一是ceres::CostFunction
参数之二是核函数，损失函数ceres::HuberLoss(1.0)
参数之三是待优化参数camera和point
    配置ceres剩下的优化方法
*/
/*******************************************************************************************/

using namespace std;

void SolveBA(BALProblem &bal_problem);

int main(int argc, char **argv) {
    // 终端运行./bundle_adjustment_ceres ../problem-16-22106-pre.txt
    if (argc != 2) {
        cout << "usage: bundle_adjustment_ceres bal_data.txt" << endl;
        return 1;
    }

    BALProblem bal_problem(argv[1]);
    bal_problem.Normalize();
    bal_problem.Perturb(0.1, 0.5, 0.5);
    bal_problem.WriteToPLYFile("initial.ply");
    SolveBA(bal_problem);
    bal_problem.WriteToPLYFile("final.ply");

    return 0;
}

void SolveBA(BALProblem &bal_problem) {
    // 返回每个点（point）和相机（camera）的“块大小”，也就是说每个点和相机在内存中占据的空间大小
    const int point_block_size = bal_problem.point_block_size(); // 3
    const int camera_block_size = bal_problem.camera_block_size(); // 9
    cout << "size" << point_block_size << " " << camera_block_size << endl;
    // 返回指向存储点和相机参数的数组的指针
    double *points = bal_problem.mutable_points();
    double *cameras = bal_problem.mutable_cameras();

    // Observations is 2 * num_observations long array observations
    // [u_1, u_2, ... u_n], where each u_i is two dimensional, the x
    // and y position of the observation.
    // 返回所有观测值的数组，其中每个观测值是一个二维坐标（x, y）。这个数组的长度是观测数量的两倍，因为每个观测值包含两个数值（u_1, u_2）
    const double *observations = bal_problem.observations();
    ceres::Problem problem;

    // 遍历每一个观测
    for (int i = 0; i < bal_problem.num_observations(); ++i) {
        ceres::CostFunction *cost_function;

        // Each Residual block takes a point and a camera as input
        // and outputs a 2 dimensional Residual
        cost_function = SnavelyReprojectionError::Create(observations[2 * i + 0], observations[2 * i + 1]);

        // If enabled use Huber's loss function.
        // 当误差大于 1.0 时，损失函数会变成线性而不是二次
        ceres::LossFunction *loss_function = new ceres::HuberLoss(1.0);

        // Each observation corresponds to a pair of a camera and a point
        // which are identified by camera_index()[i] and point_index()[i]
        // respectively.
        double *camera = cameras + camera_block_size * bal_problem.camera_index()[i];
        double *point = points + point_block_size * bal_problem.point_index()[i];

        problem.AddResidualBlock(cost_function, loss_function, camera, point);
    }

    // show some information here ...
    std::cout << "bal problem file loaded..." << std::endl;
    std::cout << "bal problem have " << bal_problem.num_cameras() << " cameras and "
              << bal_problem.num_points() << " points. " << std::endl;
    std::cout << "Forming " << bal_problem.num_observations() << " observations. " << std::endl;

    std::cout << "Solving ceres BA ... " << endl;
    ceres::Solver::Options options;
    options.linear_solver_type = ceres::LinearSolverType::SPARSE_SCHUR;
    options.minimizer_progress_to_stdout = true;
    ceres::Solver::Summary summary;
    ceres::Solve(options, &problem, &summary);
    std::cout << summary.FullReport() << "\n";
}