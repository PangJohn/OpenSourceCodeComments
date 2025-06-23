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

#ifndef GNSS_FACTOR_H
#define GNSS_FACTOR_H

#include <Eigen/Geometry>
#include <ceres/ceres.h>

#include "src/common/rotation.h"
#include "src/common/types.h"

// 不是像slambook2中自定义结构体或者类，然后在AddResidualBlock的第一个参数里进行：
// problem.AddResidualBlock( new ceres::AutoDiffCostFunction<CURVE_FITTING_COST, 1, 3>(new CURVE_FITTING_COST(x_data[i], y_data[i])),
//   nullptr,            // 核函数，损失函数
//   abc                 // 待估计参数
// );
// 而是直接写一个类，然后继承SizedCostFunction，重写Evaluate函数
class GnssFactor : public ceres::SizedCostFunction<3, 7> { // 残差维度3， 优化量维度7

public:
    explicit GnssFactor(GNSS gnss, Vector3d lever)
        : gnss_(std::move(gnss))
        , lever_(std::move(lever)) {
    }

    void updateGnssState(const GNSS &gnss) {
        gnss_ = gnss;
    }

    bool Evaluate(const double *const *parameters, double *residuals, double **jacobians) const override {
        // 先pos再quat
        Vector3d p{parameters[0][0], parameters[0][1], parameters[0][2]};
        // ceres里的存储顺序是xyzw，所以这里需要转一下才变成eigen里的顺序wxyz
        Quaterniond q{parameters[0][6], parameters[0][3], parameters[0][4], parameters[0][5]};

        Eigen::Map<Eigen::Matrix<double, 3, 1>> error(residuals);

        // p + q.toRotationMatrix() * lever_为估计（w系下的NED坐标计算值）
        // gnss_.blh为观测（w系下GNSS的NED坐标值）
        error = p + q.toRotationMatrix() * lever_ - gnss_.blh;

        Matrix3d weight = Matrix3d::Zero();
        weight(0, 0)    = 1.0 / gnss_.std[0];
        weight(1, 1)    = 1.0 / gnss_.std[1];
        weight(2, 2)    = 1.0 / gnss_.std[2];

        // err要乘信息矩阵
        // 平差通常通过 ​最小二乘法（Least Squares, LS）​​ 实现，目标是最小化残差的平方和
        // x=(B^T*P*B)^{-1}*B^T*P*l
        // x=(B^T*sqrt(P)*sqrt(P)*B)^{-1}*B^T*sqrt(P)*sqrt(P)*l
        // 从平差的角度看，当P为对角阵，上述两者必然等同
        // 当P为非对角阵时，上述两者不等，但可以则采用矩阵分解计算其平方根矩阵，比如LLT分解，使得P=LLT，则同理乘以开方了的信息矩阵
        error = weight * error;

        if (jacobians) {
            if (jacobians[0]) {
                // 记住J的维度是残差维度*优化量维度
                // Eigen::RowMajor行优先存储
                Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> jacobian_pose(jacobians[0]);
                jacobian_pose.setZero();

                jacobian_pose.block<3, 3>(0, 0) = Matrix3d::Identity();
                // ？为啥
                jacobian_pose.block<3, 3>(0, 3) = -q.toRotationMatrix() * Rotation::skewSymmetric(lever_);

                // j要乘开方了的信息矩阵
                jacobian_pose = weight * jacobian_pose;
            }
        }

        return true;
    }

private:
    GNSS gnss_;
    Vector3d lever_;
};

#endif // GNSS_FACTOR_H
