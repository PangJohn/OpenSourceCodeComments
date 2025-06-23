/*
 * OB_GINS: An Optimization-Based GNSS/INS Integrated Navigation System
 *
 * Copyright (C) 2022 i2Nav Group, Wuhan University
 *
 *     Author : Hailiang Tang
 *    Contact : thl@whu.edu.cn
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "src/factors/pose_manifold.h"
#include "src/common/rotation.h"

// 就像冯诺依曼所说的那样：“很多数学上的概念不是用来理解的，而是用来习惯的”

// 我们所能观察到的数据实际上是由一个低维流形映射到高维空间上的，即这些数据所在的空间是“嵌入在高维空间的低维流形。”
// 由于数据内部特征的限制，一些高维中的数据会产生维度上的冗余，实际上只需要比较低的维度就能唯一地表示
// 三维空间中一个球面，用x, y, z三个坐标轴确定时会产生冗余（很多在三维空间中的数据点并不在球面上）。但其实只需要用两个坐标就可以确定了，比如经度和维度。只要给定任何合法的经度和维度，我们就都能保证这个点肯定在球面上！球面是一个很典型的流形的例子，而地球就是一个很典型的“球面”啦

// Manifold将优化问题的维度降低到其自然大小。例如，限制在一条线上的量是一维对象，而不管这条线所在的环境空间的维度如何。
// 在切空间中工作不仅降低了优化算法的计算复杂度，而且提高了算法的数值性能
// 例如，三维球面上一点的切空间是与球面在该点相切的二维平面(如李群与李代数)

int PoseManifold::AmbientSize() const {
    // 返回流形的“环境空间”（ambient space）的维度
    // 3 pos和4 q
    return 7;
}

int PoseManifold::TangentSize() const {
    // 返回流形的“切空间”（tangent space）的维度
    // 3 pos和3 q
    return 6;
}

bool PoseManifold::Plus(const double *x, const double *delta, double *x_plus_delta) const {
    Eigen::Map<const Eigen::Vector3d> p_x(x);
    Eigen::Map<const Eigen::Quaterniond> q_x(x + 3);

    Eigen::Map<const Eigen::Vector3d> p_delta(delta);

    Eigen::Quaterniond q_delta = Rotation::rotvec2quaternion(Eigen::Map<const Eigen::Vector3d>(delta + 3));

    Eigen::Map<Eigen::Vector3d> p_x_plus(x_plus_delta);
    Eigen::Map<Eigen::Quaterniond> q_x_plus(x_plus_delta + 3);

    p_x_plus = p_x + p_delta;
    q_x_plus = (q_x * q_delta).normalized();

    return true;
}

bool PoseManifold::PlusJacobian(const double *x, double *jacobian) const {
    Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> jaco(jacobian);
    // topRows<6>() 获取矩阵的前 6 行（对应于 6 个自由度，即切空间的维度），设为单位阵
    // 意味着在流形上执行加法时，这 6 个自由度的变化与增量是线性相关的，变化量和增量保持一致
    jaco.topRows<6>().setIdentity();
    // 在流形上执行加法时，q的最后一维不受切空间上的变化影响，增量没有改变这一维
    jaco.bottomRows<1>().setZero();

    return true;
}

bool PoseManifold::Minus(const double *y, const double *x, double *y_minus_x) const {
    Eigen::Map<const Eigen::Vector3d> p_y(y);
    Eigen::Map<const Eigen::Quaterniond> q_y(y + 3);

    Eigen::Map<const Eigen::Vector3d> p_x(x);
    Eigen::Map<const Eigen::Quaterniond> q_x(x + 3);

    Eigen::Map<Eigen::Vector3d> p_y_minus_x(y_minus_x);
    Eigen::Map<Eigen::Vector3d> q_y_minus_x(y_minus_x + 3);

    p_y_minus_x = p_y - p_x;
    q_y_minus_x = Rotation::quaternion2vector((q_x.inverse() * q_y).normalized());

    return true;
}

bool PoseManifold::MinusJacobian(const double *x, double *jacobian) const {
    Eigen::Map<Eigen::Matrix<double, 6, 7, Eigen::RowMajor>> jaco(jacobian);

    jaco.rightCols<6>().setIdentity();
    jaco.leftCols<1>().setZero();

    return true;
}