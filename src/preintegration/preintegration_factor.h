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

#ifndef PREINTEGRATION_FACTOR_H
#define PREINTEGRATION_FACTOR_H

#include "preintegration_base.h"

#include <ceres/ceres.h>

// CostFunction类声明中，只有两个类成员变量：
// parameter_block_sizes_用于存储每个子参数块中的参数数量，parameter_block_sizes_.size()表示子参数块数量，parameter_block_sizes_[i]表示第个子参数块中的参数数量；
// num_residuals_用于存储残差数量

// CostFunction类是一个纯虚类，必须由用户派生出一个类，比如代码中的PreintegrationFactor类，用户在派生类时，必须：
// 因为继承的是ceres::CostFunction，而不是SizedCostFunction，这说明在编译阶段参数块维度是不可观的，因此确定维数在构造函数中完成：
// 构造函数1. 通过mutable_parameter_block_sizes() + pushback()来指定所有参数块的维度，有几个参数块就pushback()几次；或使用代码中的*mutable_parameter_block_sizes()直接赋容器
// 构造函数2. 通过set_num_residuals()来指定残差维度；
// 但是一样的是都要重写Evaluate函数，实现多态：override（重写）Evaluate()函数；
// 另外，在向Problem中AddResidualBlock()时，系统也会验证子参数块的数量及残差数量是否与parameter_block_sizes_和num_residuals_一致

// 如果参数块的维度能够在编译时确定，可以使用SizedCostFunction类；
// SizedCostFunction类是由CostFunction类派生得到的模板类，与CostFunction类相比，SizedCostFunction类通过模板参数确定子参数块的数量、每个子参数块中的参数数量、残差数量
// 因此，用户只需要override（重写）Evaluate()函数即可
// 注意：残差数量在编译时可以不确定，即残差数量是动态变化的，并不是常数
// 此时，SizedCostFunction的派生类可以将表示残差数量的模板参数设置为ceres::DimentionType::DYNAMIC，最终的残差数量可以通用调用基类成员函数set_num_residuals(kNumResiduals)来确定，kNumResiduals可以是变量


class PreintegrationFactor : public ceres::CostFunction {

public:
    PreintegrationFactor() = delete;

    // 构造函数接收一个 PreintegrationBase 类型的共享指针作为参数，并将其存储在成员变量 preintegration_ 中
    explicit PreintegrationFactor(std::shared_ptr<PreintegrationBase> preintegration)
        : preintegration_(std::move(preintegration)) {

        // parameter
        // mutable_parameter_block_sizes() 设置该代价函数的参数块大小。numBlocksParameters() 返回参数块的数量和大小
        // parameter_block_sizes_用于存储每个子参数块中的参数数量
        // NUM_POSE, NUM_MIX, NUM_POSE, NUM_MIX，即[7,9,7,9]
        *mutable_parameter_block_sizes() = preintegration_->numBlocksParameters();
        // 或采用如下方式
        // for (auto it : marginalization_info->keep_block_size)
        // {
        //     mutable_parameter_block_sizes()->push_back(it);//手动确定参数块大小（保留下来的参数块）
        // }

        // residual
        // 残差维度15
        set_num_residuals(preintegration_->numResiduals());
    }

    // parameters[i][c]表示第i个子参数块中的第c个参数
    // 为了便于理解，可以把parameters理解成一个二维数组，但不严谨，因为二维数组中，每一行的列数是一致的，而实际上，每个子参数块中的参数数量通常是不一致的
    // parameters不可能是nullptr
    bool Evaluate(const double *const *parameters, double *residuals, double **jacobians) const override {
        // construct state
        IntegrationState state0, state1;

        // ？待优化量的姿态是四维的q，残差的是三维，要怎么处理？是那个省略一列就ok了吗

        // constructState将待优化参数赋给state0和state1
        // earth时，p q 加一起7维 v bg ba 加一起9维，则有：
        // parameters共四行 维数为[7,9,7,9]
        preintegration_->constructState(parameters, state0, state1);

        // residual
        // 残差维度15*1，顺序为pvq(9)和bgba(6)
        preintegration_->evaluate(state0, state1, residuals);

        if (jacobians) {
            if (jacobians[0]) { // j可以map成15*7
                preintegration_->residualJacobianPose0(state0, state1, jacobians[0]);
            }
            if (jacobians[1]) { // j可以map成15*9
                preintegration_->residualJacobianMix0(state0, state1, jacobians[1]);
            }
            if (jacobians[2]) { // j可以map成15*7
                preintegration_->residualJacobianPose1(state0, state1, jacobians[2]);
            }
            if (jacobians[3]) { // j可以map成15*9
                preintegration_->residualJacobianMix1(state0, state1, jacobians[3]);
            }
        }

        return true;
    }

private:
    std::shared_ptr<PreintegrationBase> preintegration_;
};

#endif // PREINTEGRATION_FACTOR_H
