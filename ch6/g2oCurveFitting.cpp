#include <iostream>
#include <g2o/core/g2o_core_api.h>
#include <g2o/core/base_vertex.h>
#include <g2o/core/base_unary_edge.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/optimization_algorithm_gauss_newton.h>
#include <g2o/core/optimization_algorithm_dogleg.h>
#include <g2o/solvers/dense/linear_solver_dense.h>
#include <Eigen/Core>
#include <opencv2/core/core.hpp>
#include <cmath>
#include <chrono>

/*******************************************************************************************/
/*
思路：
    定义好optimizer.setAlgorithm(solver)中的solver
其中要给出熟悉的typedef的BlockSolverType和LinearSolverType，还要定义优化类型，比如OptimizationAlgorithmLevenberg
    自定义顶点类CurveFittingVertex，给出维度3（因为是abc）和类型Eigen::Vector3d
_estimate是顶点存储的值，由v->setEstimate在main里赋值
要自定义的是oplusImpl，即更新方式，这里直接加
    自定义边类CurveFittingEdge，给出维度1和类型double，给出连接的顶点
_measurement是观测值，由edge->setMeasurement在main里赋值
需要自己把_vertices[i]转换类型到自己定义的顶点，由_estimate获取顶点的值，即这里的abc
重写虚函数computeError计算_error，方法是_measurement - std::exp(abc(0, 0) * _x * _x + abc(1, 0) * _x + abc(2, 0))
重写虚函数linearizeOplus计算雅可比，存入_jacobianOplusXi
setInformation设置信息矩阵
    配置g2o剩下的优化方法
*/
/*******************************************************************************************/

using namespace std;

// 曲线模型的顶点，模板参数：优化变量维度和数据类型
// 自定义顶点从BaseVertex派生，需要重写虚函数
class CurveFittingVertex : public g2o::BaseVertex<3, Eigen::Vector3d> { // 顶点（待优化变量）是个三维数据abc，用Eigen::Vector3d描述
public:
  // Eigen 库的一个宏，它的作用是确保在 Eigen 类型的数据结构（如 Eigen::Vector3d）中，内存的对齐方式符合 Eigen 库的要求
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  // 重置
  virtual void setToOriginImpl() override {
    _estimate << 0, 0, 0; // _estimate其实就是这个Eigen::Vector3d参数
  }

  // 更新
  virtual void oplusImpl(const double *update) override {
    // 有时可能没这么简单，比如李群左乘更新
    _estimate += Eigen::Vector3d(update);
  }

  // 存盘和读盘：留空
  virtual bool read(istream &in) {}

  virtual bool write(ostream &out) const {}
};

// 误差模型 模板参数：观测值维度，类型，连接顶点类型
//BaseUnaryEdge单元边（只和一个顶点有关系） BaseBinaryEdge双元边 BaseMultiEdge超边
class CurveFittingEdge : public g2o::BaseUnaryEdge<1, double, CurveFittingVertex> { // 边（误差）是个一维数据，用double描述，连接的顶点是CurveFittingVertex
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  CurveFittingEdge(double x) : BaseUnaryEdge(), _x(x) {}

  // 计算曲线模型误差
  virtual void computeError() override {
    // static_cast 是 C++ 中用于类型转换的操作符之一。它用于在类层次结构中进行合法的类型转换，例如从父类指针转换为子类指针。如果类型转换不合适，编译器会报错。
    const CurveFittingVertex *v = static_cast<const CurveFittingVertex *> (_vertices[0]);
    const Eigen::Vector3d abc = v->estimate();
    _error(0, 0) = _measurement - std::exp(abc(0, 0) * _x * _x + abc(1, 0) * _x + abc(2, 0));
  }

  // 计算雅可比矩阵
  virtual void linearizeOplus() override {
    const CurveFittingVertex *v = static_cast<const CurveFittingVertex *> (_vertices[0]);
    const Eigen::Vector3d abc = v->estimate();
    double y = exp(abc[0] * _x * _x + abc[1] * _x + abc[2]);
    _jacobianOplusXi[0] = -_x * _x * y;
    _jacobianOplusXi[1] = -_x * y;
    _jacobianOplusXi[2] = -y;
  }

  virtual bool read(istream &in) {}

  virtual bool write(ostream &out) const {}

public:
  double _x;  // x 值， y 值为 _measurement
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

  // 构建图优化，先设定g2o
  typedef g2o::BlockSolver<g2o::BlockSolverTraits<3, 1>> BlockSolverType;  // 每个误差项优化变量维度为3，观测维度为1
  // PoseMatrixType是BlockSolverType 中定义的矩阵类型，通常是与优化变量（如位姿）相关的矩阵
  typedef g2o::LinearSolverDense<BlockSolverType::PoseMatrixType> LinearSolverType; // 线性求解器类型

  // 梯度下降方法，可以从GN, LM, DogLeg 中选
  // 创建了一个OptimizationAlgorithmGaussNewton求解器，通过构造函数传入一个 BlockSolver（块求解器），块求解器使用一个 LinearSolverDense（密集线性求解器）
  // 除了OptimizationAlgorithmGaussNewton，还有Dogleg，levenberg（列文伯格Levenberg-Marquardt，即LM）
  auto solver = new g2o::OptimizationAlgorithmGaussNewton(
    g2o::make_unique<BlockSolverType>(g2o::make_unique<LinearSolverType>()));

  g2o::SparseOptimizer optimizer;     // 图模型
  optimizer.setAlgorithm(solver);   // 设置求解器
  optimizer.setVerbose(true);       // 打开调试输出

  // 往图中增加顶点
  CurveFittingVertex *v = new CurveFittingVertex();
  v->setEstimate(Eigen::Vector3d(ae, be, ce));  // 顶点（待优化参数）的初始值
  v->setId(0);
  optimizer.addVertex(v);

  // 往图中增加边
  for (int i = 0; i < N; i++) {
    CurveFittingEdge *edge = new CurveFittingEdge(x_data[i]);
    edge->setId(i);
    edge->setVertex(0, v);                // 设置连接的顶点
    edge->setMeasurement(y_data[i]);      // 观测数值
    edge->setInformation(Eigen::Matrix<double, 1, 1>::Identity() * 1 / (w_sigma * w_sigma)); // 信息矩阵：协方差矩阵之逆
    optimizer.addEdge(edge);
  }

  // 执行优化
  cout << "start optimization" << endl;
  chrono::steady_clock::time_point t1 = chrono::steady_clock::now();

  optimizer.initializeOptimization(); // g2o初始优化器
  optimizer.optimize(10); // g2o初始优化器最大迭代次数

  chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
  chrono::duration<double> time_used = chrono::duration_cast<chrono::duration<double>>(t2 - t1);
  cout << "solve time cost = " << time_used.count() << " seconds. " << endl;

  // 输出优化值
  Eigen::Vector3d abc_estimate = v->estimate(); // g2o顶点（待优化参数）的优化值

  cout << "estimated model: " << abc_estimate.transpose() << endl;

  return 0;
}