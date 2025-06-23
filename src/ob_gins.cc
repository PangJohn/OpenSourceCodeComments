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

#include "src/common/earth.h"
#include "src/common/types.h"

#include "src/fileio/filesaver.h"
#include "src/fileio/gnssfileloader.h"
#include "src/fileio/imufileloader.h"

#include "src/factors/gnss_factor.h"
#include "src/factors/marginalization_factor.h"
#include "src/factors/pose_manifold.h"
#include "src/preintegration/imu_error_factor.h"
#include "src/preintegration/preintegration.h"
#include "src/preintegration/preintegration_factor.h"

#include <absl/strings/str_format.h>
#include <absl/time/clock.h>
#include <deque>
#include <iomanip>
#include <yaml-cpp/yaml.h>

#define INTEGRATION_LENGTH 1.0
#define MINIMUM_INTERVAL 0.001

int isNeedInterpolation(const IMU &imu0, const IMU &imu1, double mid);
void imuInterpolation(const IMU &imu01, IMU &imu00, IMU &imu11, double mid);

void writeNavResult(double time, const Vector3d &origin, const IntegrationState &state, FileSaver &navfile,
                    FileSaver &errfile);

int main(int argc, char *argv[]) {

    if (argc != 2) {
        std::cout << "usage: ob_gins ob_gins.yaml" << std::endl;
        return -1;
    }

    std::cout << "\nOB_GINS: An Optimization-Based GNSS/INS Integrated Navigation System\n\n";

    auto ts = absl::Now();

    // 读取配置
    // load configuration
    YAML::Node config;
    std::vector<double> vec;
    try {
        config = YAML::LoadFile(argv[1]);
    } catch (YAML::Exception &exception) {
        std::cout << "Failed to read configuration file" << std::endl;
        return -1;
    }

    // 时间信息
    // processing time
    int windows   = config["windows"].as<int>(); // FGO用了滑窗（丢弃最开始的）
    int starttime = config["starttime"].as<int>();
    int endtime   = config["endtime"].as<int>();

    // 迭代次数
    // number of iterations
    int num_iterations = config["num_iterations"].as<int>();

    // 进行GNSS粗差检测
    // Do GNSS outlier culling
    bool is_outlier_culling = config["is_outlier_culling"].as<bool>(); // ？

    // 初始化信息
    // initialization
    vec = config["initvel"].as<std::vector<double>>();
    Vector3d initvel(vec.data());
    vec = config["initatt"].as<std::vector<double>>();
    Vector3d initatt(vec.data());
    initatt *= D2R;

    vec = config["initgb"].as<std::vector<double>>();
    Vector3d initbg(vec.data());
    initbg *= D2R / 3600.0;
    vec = config["initab"].as<std::vector<double>>();
    Vector3d initba(vec.data());
    initba *= 1.0e-5;

    // 数据文件
    // data file
    std::string gnsspath   = config["gnssfile"].as<std::string>();
    std::string imupath    = config["imufile"].as<std::string>();
    std::string outputpath = config["outputpath"].as<std::string>();
    int imudatalen         = config["imudatalen"].as<int>();
    int imudatarate        = config["imudatarate"].as<int>();

    // 是否考虑地球自转
    // consider the Earth's rotation
    bool isearth = config["isearth"].as<bool>();

    GnssFileLoader gnssfile(gnsspath);
    ImuFileLoader imufile(imupath, imudatalen, imudatarate);
    FileSaver navfile(outputpath + "/OB_GINS_TXT.nav", 11, FileSaver::TEXT);
    FileSaver errfile(outputpath + "/OB_GINS_IMU_ERR.bin", 7, FileSaver::BINARY);
    if (!imufile.isOpen() || !navfile.isOpen() || !navfile.isOpen() || !errfile.isOpen()) {
        std::cout << "Failed to open data file" << std::endl;
        return -1;
    }

    // 安装参数
    // installation parameters
    vec = config["antlever"].as<std::vector<double>>();
    Vector3d antlever(vec.data());
    vec = config["odolever"].as<std::vector<double>>();
    Vector3d odolever(vec.data());
    vec = config["bodyangle"].as<std::vector<double>>(); // ？安装教会会怎么补偿呢
    Vector3d bodyangle(vec.data());
    bodyangle *= D2R;

    // IMU噪声参数
    // IMU noise parameters
    auto parameters          = std::make_shared<IntegrationParameters>();
    parameters->gyr_arw      = config["imumodel"]["arw"].as<double>() * D2R / 60.0;
    parameters->gyr_bias_std = config["imumodel"]["gbstd"].as<double>() * D2R / 3600.0;
    parameters->acc_vrw      = config["imumodel"]["vrw"].as<double>() / 60.0;
    parameters->acc_bias_std = config["imumodel"]["abstd"].as<double>() * 1.0e-5;
    parameters->corr_time    = config["imumodel"]["corrtime"].as<double>() * 3600;

    bool isuseodo       = config["odometer"]["isuseodo"].as<bool>();
    vec                 = config["odometer"]["std"].as<std::vector<double>>();
    parameters->odo_std = Vector3d(vec.data());
    parameters->odo_srw = config["odometer"]["srw"].as<double>() * 1e-6;
    parameters->lodo    = odolever;
    parameters->abv     = bodyangle;

    // GNSS仿真中断配置
    // GNSS outage parameters
    bool isuseoutage = config["isuseoutage"].as<bool>();
    int outagetime   = config["outagetime"].as<int>();
    int outagelen    = config["outagelen"].as<int>();
    int outageperiod = config["outageperiod"].as<int>();

    auto gnssthreshold = config["gnssthreshold"].as<double>();

    // 数据文件调整
    // data alignment
    IMU imu_cur, imu_pre;
    do {
        imu_pre = imu_cur;
        imu_cur = imufile.next();
    } while (imu_cur.time < starttime);

    GNSS gnss;
    do {
        gnss = gnssfile.next();
    } while (gnss.time < starttime);

    // 初始位置, 求相对
    Vector3d station_origin = gnss.blh;
    parameters->gravity     = Earth::gravity(gnss.blh);
    gnss.blh                = Earth::global2local(station_origin, gnss.blh);

    // 站心坐标系原点
    parameters->station = station_origin;

    std::vector<IntegrationState> statelist(windows + 1); // 系统代码存储以此
    std::vector<IntegrationStateData> statedatalist(windows + 1); // ceres优化量以此
    std::deque<std::shared_ptr<PreintegrationBase>> preintegrationlist;
    std::deque<GNSS> gnsslist;
    std::deque<double> timelist;

    Preintegration::PreintegrationOptions preintegration_options = Preintegration::getOptions(isuseodo, isearth);

    // 初始状态
    // initialization
    IntegrationState state_curr = {
        .time = round(gnss.time),
        // n系： IMU的纬经高 = GNSS的纬经高 - Cb.n*Lgnss.b
        .p    = gnss.blh - Rotation::euler2quaternion(initatt) * antlever,
        .q    = Rotation::euler2quaternion(initatt),
        .v    = initvel,
        .bg   = initbg,
        .ba   = initba,
        .sodo = 0.0,
        .abv  = {bodyangle[1], bodyangle[2]}, // ？为什么一开始安装角是只有横滚和俯仰呢
    };
    std::cout << "Initilization at " << gnss.time << " s " << std::endl;

    statelist[0]     = state_curr;
    statedatalist[0] = Preintegration::stateToData(state_curr, preintegration_options);
    gnsslist.push_back(gnss);

    double sow = round(gnss.time);
    timelist.push_back(sow);

    // 初始预积分
    // Initial preintegration
    // 把新的std::shared_ptr<PreintegrationBase>智能指针（决定了预积分选哪种）传入容器preintegrationlist
    // 即：根据preintegration_options的自定义内容决定用扔进容器的是哪个派生类，从而就用哪个重写的integrationProcess函数等等
    // 四个选项：normal earth odo earth_odo
    // 语法上，emplace_back会直接在容器的末尾“就地构造”元素，而不需要像push_back一样先创建临时对象然后再拷贝或移动
    preintegrationlist.emplace_back(
        Preintegration::createPreintegration(parameters, imu_pre, state_curr, preintegration_options));

    // 读取下一个整秒GNSS
    gnss                = gnssfile.next();
    parameters->gravity = Earth::gravity(gnss.blh);
    gnss.blh            = Earth::global2local(station_origin, gnss.blh);

    // 边缘化信息
    std::shared_ptr<MarginalizationInfo> last_marginalization_info;
    std::vector<double *> last_marginalization_parameter_blocks;

    // 下一个积分节点
    sow += INTEGRATION_LENGTH;

    while (true) {
        if ((imu_cur.time > endtime) || imufile.isEof()) {
            break;
        }

        // 加入IMU数据
        // Add new imu data to preintegration
        // 在imu采样的delta(t，m-1，m)尺寸上完成：compensationBias，机械编排，更新预积分，噪声传播（更新系统状态雅克比和协方差矩阵）
        // 即完成了论文中的绝大部分工作
        preintegrationlist.back()->addNewImu(imu_cur);

        imu_pre = imu_cur;
        imu_cur = imufile.next();

        // 旧节点在积分周期内 新节点在积分周期外 
        if (imu_cur.time > sow) {
            // 当前IMU数据时间等于GNSS数据时间, 读取新的GNSS
            // add GNSS and read new GNSS
            if (fabs(gnss.time - sow) < MINIMUM_INTERVAL) {
                gnsslist.push_back(gnss);

                // 找到第一个在阈值抗差0.2m内的有效gnss数据
                gnss = gnssfile.next();
                while ((gnss.std[0] > gnssthreshold) || (gnss.std[1] > gnssthreshold) ||
                       (gnss.std[2] > gnssthreshold)) {
                    gnss = gnssfile.next();
                }

                // 中断配置
                // do GNSS outage
                if (isuseoutage) {
                    if (lround(gnss.time) == outagetime) {
                        std::cout << "GNSS outage at " << outagetime << " s" << std::endl;
                        for (int k = 0; k < outagelen; k++) {
                            gnss = gnssfile.next();
                        }
                        outagetime += outageperiod;
                    }
                }

                parameters->gravity = Earth::gravity(gnss.blh);
                gnss.blh            = Earth::global2local(station_origin, gnss.blh);
                if (gnssfile.isEof()) {
                    gnss.time = 0;
                }
            }

            // IMU内插处理
            // IMU interpolation
            int isneed = isNeedInterpolation(imu_pre, imu_cur, sow);
            if (isneed == -1) { // 旧节点在积分周期内 新节点在积分周期外 旧节点接近
            } else if (isneed == 1) {
                 // 旧节点在积分周期内 新节点在积分周期外 新节点接近
                preintegrationlist.back()->addNewImu(imu_cur);
                // 这个节点作为周期内的第一个点
                imu_pre = imu_cur;
                imu_cur = imufile.next();
            } else if (isneed == 2) {
                // 旧节点在积分周期内 新节点在积分周期外 内插
                // 利用cur的数据，产生新的时间戳在sow和cur的两个数据
                imuInterpolation(imu_cur, imu_pre, imu_cur, sow);
                preintegrationlist.back()->addNewImu(imu_pre);
            }
            // 截至现在，imu_pre都已经addNewImu()过了，imu_cur还未操作
            // gnss靠近旧：imu_pre在积分周期内的原始数据，imu_cur在积分周期外的原始数据，即：对imu_cur先组合再解算
            // gnss靠近新：imu_pre在积分周期外的原始数据，imu_cur在积分周期外的原始数据，即：对imu_cur先解算再组合
            // gnss都不靠近：imu_pre在积分周期sow的插值数据，imu_cur在积分周期外的插值数据，即：前半部分解算，组合，后半部分解算

            // 下一个积分节点
            // next time node
            timelist.push_back(sow);
            sow += INTEGRATION_LENGTH;

            // 当前整秒状态加入到滑窗中
            state_curr                               = preintegrationlist.back()->currentState();
            statelist[preintegrationlist.size()]     = state_curr;
            statedatalist[preintegrationlist.size()] = Preintegration::stateToData(state_curr, preintegration_options);

            // 构建优化问题
            // construct optimization problem
            {
                ceres::Problem::Options problem_options;
                // 启用快速移除选项。这个选项允许在问题中移除某些约束或者变量时，效率更高，特别是在大规模问题中
                problem_options.enable_fast_removal = true;

                ceres::Problem problem(problem_options);
                ceres::Solver solver;
                ceres::Solver::Summary summary;
                ceres::Solver::Options options;
                options.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;
                // 稀疏的正规化Cholesky分解
                options.linear_solver_type         = ceres::SPARSE_NORMAL_CHOLESKY;
                options.num_threads                = 4;

                // 参数块
                // AddParameterBlock，为什么需要？可以看到，在后面的AddResidualBlock都会传参statedatalist
                // 也就是，如果不用对优化参数进行重新参数化，不用mainfold等等，就完全不用AddParameterBlock
                // 体现滑窗：k <= preintegrationlist.size()
                // ？AddParameterBlock、GnssFactor总长度为什么是size+1，而预积分不是
                for (size_t k = 0; k <= preintegrationlist.size(); k++) {
                    // 位姿
                    // 用于表示位姿（pose）约束的流形（manifold）
                    ceres::Manifold *manifold = new PoseManifold();
                    // Preintegration::numPoseParameter()返回这个位姿参数的维度 7
                    problem.AddParameterBlock(statedatalist[k].pose, Preintegration::numPoseParameter(), manifold);

                    problem.AddParameterBlock(statedatalist[k].mix,
                                              Preintegration::numMixParameter(preintegration_options));
                    
                    // 在老版本中，想实现流形的建模，使用的是 LocalParameterization 类
                    // 在 V2.1.0 版本时，新增了 Manifolds 类
                    // 在 V2.2.0 时，Ceres-Solver 官方将 LocalParameterization 类删除了

                    // 如果是自己定义的数据结构，则可以继承ceres::LocalParameterization自己定义
                    // LocalParameterization用于定义局部更新规则，确保参数在优化过程中局部增量更新是合法的（例如，旋转增量和位置增量）
                    // 比如优化对象是一个7维的pose(Eigen::Quaterniond, Eigen::Vector3d)，7维参数，自由度为6，如下VINS-MONO的例子：
                    // ceres::LocalParameterization *local_parameterization = new PoseLocalParameterization();
                    // problem.AddParameterBlock(para_Pose[i], 7, local_parameterization);
                    // problem.AddParameterBlock(para_SpeedBias[i], 9);

                    // 当四元数为优化的对象时，需要调用ceres::QuaternionParameterization来消除自由度冗余
                    // QuaternionParameterization 是一个专门用于处理 四元数 的流形（Manifold）
                    // 而原代码的PoseManifold 是一个更为通用的流形，通常用于处理表示位姿（Position + Orientation）的一组参数。位姿通常由pose和如四元数组成。
                    // double para_qic[4] = {1, 0, 0, 0};
                    // problem.AddParameterBlock(para_qic, 4, new ceres::QuaternionParameterization);
                }

                // GNSS残差
                // GNSS factors
                int index = 0;

                // GNSS抗差算法研究：
                // 卡尔曼滤波算法中一旦出现量测粗差而没有即刻判断和剔除，对后续的状态估计都会造成持续影响；
                // 图优化算法则可以充分利用滑窗内的良好GNSS观测数据对滑窗内的GNSS粗差进行准确甄别和剔除，从而得到干净的当前状态估计

                // 只有GNSS因子使用了LossFunction类的Huber损失函数（即核函数）HuberLoss，用于剔除异常值，降低异常值的权重
                // 其他因子未使用损失函数，只有gnss用
                ceres::LossFunction *loss_function = new ceres::HuberLoss(1.0);
                // gnss_residualblock_id容器存储每个 GNSS 数据项对应的残差块的ID(ResidualBlockId)+时间戳(gnss.time)
                std::vector<std::pair<double, ceres::ResidualBlockId>> gnss_residualblock_id;
                for (const auto &gnss : gnsslist) {
                    auto factor = new GnssFactor(gnss, antlever);
                    for (size_t i = index; i <= preintegrationlist.size(); ++i) {
                        if (fabs(gnss.time - timelist[i]) < MINIMUM_INTERVAL) {
                            auto id = problem.AddResidualBlock(factor, loss_function, statedatalist[i].pose);
                            gnss_residualblock_id.push_back(std::make_pair(gnss.time, id));
                            index++;
                            break;
                        }
                    }
                }
                /*
                * 概述流程
                *   预积分的意义
                *       IMU预积分的主线就是：求解相邻两帧之间PVQ增量的测量值，试图通过在既有IMU预积分测量值上添加一个近似修正量的方式来避免重新积分
                *       即：在进行非线性优化之前，利用相邻节点之间的 IMU 数据预先积分出与积分起点位姿无关的相对位置、速度、姿态增量。（常乐 硕士论文）
                *   IMU的每个采样时刻
                *       更新delta_state_和jacobian_(15*15)和sqrt_information_(15*15)，都是base自定义的成员变量，与ceres无关
                *   ceres的每个预积分节点：
                *       【分步公式】用jacobian_获得应该更正的零偏，然后获得更正过零偏的delta_state_，作为残差的估计
                *       【完整公式】用预积分在k-1到k的公式(Factor)、k-1和k的状态(State)推算出算出一个预积分，作为残差的观测
                *       由上两条可以得出残差，记得乘sqrt_information_
                *       用k-1和k的状态(State)推算出ceres的雅可比，记得乘sqrt_information_
                */

                // 预积分残差
                // preintegration factors
                // 长度不再是preintegrationlist.size() + 1，而是size
                for (size_t k = 0; k < preintegrationlist.size(); k++) {
                    auto factor = new PreintegrationFactor(preintegrationlist[k]);
                    // PreintegrationBase可以理解为，送进去的每一个因子都是PreintegrationBase的派生类的实例，每个因子作用时段就是delta(k-1,k)
                    // 因此协方差、信息矩阵、雅可比都是就一个在传播的量，都是这个示例的private成员
                    problem.AddResidualBlock(factor, nullptr, statedatalist[k].pose, statedatalist[k].mix,
                                             statedatalist[k + 1].pose, statedatalist[k + 1].mix);
                }

                {
                    // IMU误差控制
                    // add IMU bias-constraint factors
                    auto factor = new ImuErrorFactor(*preintegrationlist.rbegin());
                    problem.AddResidualBlock(factor, nullptr, statedatalist[preintegrationlist.size()].mix);
                }

                // 边缘化残差
                // prior factor
                if (last_marginalization_info && last_marginalization_info->isValid()) {
                    auto factor = new MarginalizationFactor(last_marginalization_info);
                    problem.AddResidualBlock(factor, nullptr, last_marginalization_parameter_blocks);
                }

                // 求解最小二乘
                // solve the Least-Squares problem
                // 分成两段1/4和3/4，一是为了控制GNSS质量；二是快速获取一个初步的解并进行粗略优化，之后再细致优化，逐步提高解的精度
                options.max_num_iterations = num_iterations / 4;
                solver.Solve(options, &problem, &summary);

                // TODO: Just a example, you need remodify.
                // Do GNSS outlier culling using chi-square test
                if (is_outlier_culling && !gnss_residualblock_id.empty()) {
                    // 3 degrees of freedom, 0.05
                    // 是在自由度为3和显著性水平为0.05的卡方分布下的临界值，卡方值大于这个阈值的点被认为是异常值（外点）
                    double chi2_threshold = 7.815;

                    // Find GNSS outliers in the window
                    // gnss_outlier用于存储被判定为外点的GNSS测量的时间戳
                    std::unordered_set<double> gnss_outlier;
                    for (size_t k = 0; k < gnsslist.size(); k++) {
                        auto time = gnss_residualblock_id[k].first;
                        auto id   = gnss_residualblock_id[k].second;

                        double cost;
                        double chi2;

                        // EvaluateResidualBlock针对单个残差块（ResidualBlock）计算其残差值、雅可比矩阵及梯度信息，是优化过程中评估残差的核心实现
                        // ceres::Solve内部会调用Problem::Evaluate方法，遍历所有已添加的残差块，并对每个残差块调用EvaluateResidualBlock进行独立评估
                        // 获得每个时刻的GNSS因子残差块对应的一个验后残差平方和
                        problem.EvaluateResidualBlock(id, false, &cost, nullptr, nullptr);
                        // ？经验吗，根据最小二乘法的原理，卡方值是残差平方和的两倍
                        chi2 = cost * 2;

                        if (chi2 > chi2_threshold) {
                            gnss_outlier.insert(time);

                            // Reweigthed GNSS
                            double scale = sqrt(chi2 / chi2_threshold);
                            gnsslist[k].std *= scale;
                        }
                    }
                    // // Log outliers
                    // if (!gnss_outlier.empty()) {
                    //     std::string log = absl::StrFormat("Reweight GNSS outlier at %g:", sow - 1);
                    //     for (const auto& time:gnss_outlier) {
                    //         absl::StrAppendFormat(&log, " %g", time);
                    //     }
                    //     std::cout << log << std::endl;
                    // }

                    // Remove all old GNSS factors
                    for (const auto &block : gnss_residualblock_id) {
                        problem.RemoveResidualBlock(block.second);
                    }

                    // Add GNSS factors without loss function
                    // 变化1，不要损失函数了，变化2，std会改变error和jacobi
                    index = 0;
                    for (auto &gnss : gnsslist) {
                        auto factor = new GnssFactor(gnss, antlever);
                        for (size_t i = index; i <= preintegrationlist.size(); ++i) {
                            if (fabs(gnss.time - timelist[i]) < MINIMUM_INTERVAL) {
                                problem.AddResidualBlock(factor, nullptr, statedatalist[i].pose);
                                index++;
                                break;
                            }
                        }
                    }
                }

                options.max_num_iterations = num_iterations * 3 / 4;
                solver.Solve(options, &problem, &summary);

                // 输出进度
                // output the percentage
                int percent            = ((int) sow - starttime) * 100 / (endtime - starttime);
                static int lastpercent = 0;
                if (abs(percent - lastpercent) >= 1) {
                    lastpercent = percent;
                    std::cout << "Percentage: " << std::setw(3) << percent << "%\r";
                    flush(std::cout);
                }
            }

            // 如果IMU预积分因子的数量超过滑动窗口大小，使用舒尔补（Schur消元）边缘化历史信息，并将其转为先验信息

            // 平滑算法对比研究：当我们把滑动窗口的长度设置到很大时，整个图优化状态估计等效于全时段的状态估计，可以实现全时段的最优状态估计，
            // 此时图优化算法的抗粗差能力可以被更充分地表现出来（相比于传统RTS反向平滑算法或双向滤波算法）
            if (preintegrationlist.size() == static_cast<size_t>(windows)) {
                {
                    // 添加边缘化残差因子
                    // marginalization
                    std::shared_ptr<MarginalizationInfo> marginalization_info = std::make_shared<MarginalizationInfo>();
                    if (last_marginalization_info && last_marginalization_info->isValid()) {

                        std::vector<int> marginilized_index;
                        for (size_t k = 0; k < last_marginalization_parameter_blocks.size(); k++) {
                            if (last_marginalization_parameter_blocks[k] == statedatalist[0].pose ||
                                last_marginalization_parameter_blocks[k] == statedatalist[0].mix) {
                                marginilized_index.push_back(static_cast<int>(k));
                            }
                        }

                        auto factor   = std::make_shared<MarginalizationFactor>(last_marginalization_info);
                        auto residual = std::make_shared<ResidualBlockInfo>(
                            factor, nullptr, last_marginalization_parameter_blocks, marginilized_index);
                        marginalization_info->addResidualBlockInfo(residual);
                    }

                    // 添加最老的IMU预积分残差因子
                    // preintegration factors
                    {
                        auto factor   = std::make_shared<PreintegrationFactor>(preintegrationlist[0]);
                        auto residual = std::make_shared<ResidualBlockInfo>(
                            factor, nullptr,
                            std::vector<double *>{statedatalist[0].pose, statedatalist[0].mix, statedatalist[1].pose,
                                                  statedatalist[1].mix},
                            std::vector<int>{0, 1});
                        marginalization_info->addResidualBlockInfo(residual);
                    }

                    // 添加最老的GNSS残差因子
                    // GNSS factors
                    {
                        if (fabs(timelist[0] - gnsslist[0].time) < MINIMUM_INTERVAL) {
                            auto factor   = std::make_shared<GnssFactor>(gnsslist[0], antlever);
                            auto residual = std::make_shared<ResidualBlockInfo>(
                                factor, nullptr, std::vector<double *>{statedatalist[0].pose}, std::vector<int>{});
                            marginalization_info->addResidualBlockInfo(residual);
                        }
                    }

                    // 边缘化处理
                    // do marginalization
                    marginalization_info->marginalization();

                    // 数据指针调整
                    // get new pointers
                    std::unordered_map<long, double *> address;
                    for (size_t k = 1; k <= preintegrationlist.size(); k++) {
                        address[reinterpret_cast<long>(statedatalist[k].pose)] = statedatalist[k - 1].pose;
                        address[reinterpret_cast<long>(statedatalist[k].mix)]  = statedatalist[k - 1].mix;
                    }
                    last_marginalization_parameter_blocks = marginalization_info->getParamterBlocks(address);
                    last_marginalization_info             = std::move(marginalization_info);
                }

                // 滑窗处理
                // sliding window
                {
                    if (lround(timelist[0]) == lround(gnsslist[0].time)) {
                        gnsslist.pop_front();
                    }
                    timelist.pop_front();
                    preintegrationlist.pop_front();

                    for (int k = 0; k < windows; k++) {
                        statedatalist[k] = statedatalist[k + 1];
                        statelist[k]     = Preintegration::stateFromData(statedatalist[k], preintegration_options);
                    }
                    statelist[windows] = Preintegration::stateFromData(statedatalist[windows], preintegration_options);
                    state_curr         = statelist[windows];
                }
            } else {
                state_curr =
                    Preintegration::stateFromData(statedatalist[preintegrationlist.size()], preintegration_options);
            }

            // write result
            writeNavResult(*timelist.rbegin(), station_origin, state_curr, navfile, errfile);

            // 新建立新的预积分
            // build a new preintegration object
            preintegrationlist.emplace_back(
                Preintegration::createPreintegration(parameters, imu_pre, state_curr, preintegration_options));
        } else {
            // 如果还在一个积分周期内，就只正常记录（200hz）
            // 返回一个反向迭代器，指向容器的最后一个元素
            auto integration = *preintegrationlist.rbegin();
            writeNavResult(integration->endTime(), station_origin, integration->currentState(), navfile, errfile);
        }
    }

    navfile.close();
    errfile.close();
    imufile.close();
    gnssfile.close();

    auto te = absl::Now();
    std::cout << std::endl << std::endl << "Cost " << absl::ToDoubleSeconds(te - ts) << " s in total" << std::endl;

    return 0;
}

void writeNavResult(double time, const Vector3d &origin, const IntegrationState &state, FileSaver &navfile,
                    FileSaver &errfile) {
    vector<double> result;

    Vector3d pos = Earth::local2global(origin, state.p);
    pos.segment(0, 2) *= R2D;
    Vector3d att = Rotation::quaternion2euler(state.q) * R2D;
    Vector3d vel = state.v;
    Vector3d bg  = state.bg * R2D * 3600;
    Vector3d ba  = state.ba * 1e5;

    {
        result.clear();

        result.push_back(0);
        result.push_back(time);
        result.push_back(pos[0]);
        result.push_back(pos[1]);
        result.push_back(pos[2]);
        result.push_back(vel[0]);
        result.push_back(vel[1]);
        result.push_back(vel[2]);
        result.push_back(att[0]);
        result.push_back(att[1]);
        result.push_back(att[2]);
        navfile.dump(result);
    }

    {
        result.clear();

        result.push_back(time);
        result.push_back(bg[0]);
        result.push_back(bg[1]);
        result.push_back(bg[2]);
        result.push_back(ba[0]);
        result.push_back(ba[1]);
        result.push_back(ba[2]);
        result.push_back(state.sodo);
        errfile.dump(result);
    }
}

// cur pre cur sow
void imuInterpolation(const IMU &imu01, IMU &imu00, IMU &imu11, double mid) {
    double time = mid;

    double scale = (imu01.time - time) / imu01.dt;
    IMU buff     = imu01;

    // imu00的time是sow
    imu00.time   = time;
    // imu00的dt是pre到sow的时间
    imu00.dt     = buff.dt - (buff.time - time);
    // 原cur的数据分一个比例到imu00
    imu00.dtheta = buff.dtheta * (1 - scale);
    imu00.dvel   = buff.dvel * (1 - scale);
    imu00.odovel = buff.odovel * (1 - scale);

    // imu11的time是cur
    imu11.time   = buff.time;
    // imu11的dt是sow到cur的时间
    imu11.dt     = buff.time - time;
    // 原cur的数据分一个比例到imu11
    imu11.dtheta = buff.dtheta * scale;
    imu11.dvel   = buff.dvel * scale;
    imu11.odovel = buff.odovel * scale;
}

int isNeedInterpolation(const IMU &imu0, const IMU &imu1, double mid) {
    double time = mid;

    if (imu0.time < time && imu1.time > time) {
        double dt = time - imu0.time;

        // 前一个历元接近
        // close to the first epoch
        if (dt < 0.0001) {
            return -1;
        }

        // 后一个历元接近
        // close to the second epoch
        dt = imu1.time - time;
        if (dt < 0.0001) {
            return 1;
        }

        // 需内插
        // need interpolation
        return 2;
    }

    return 0;
}
