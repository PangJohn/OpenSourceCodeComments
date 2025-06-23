#include <iostream>
#include <string>
#include <fstream>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "ceres/ceres.h"
#include <sophus/so3.hpp>
#include <sophus/se3.hpp>

using namespace std; 

typedef Eigen::Matrix<double, 6, 1> Vector6d;
typedef Eigen::Matrix<double, 6, 6> Matrix6d;

Eigen::Quaterniond Rotvec2Quat(Eigen::Vector3d rotvec) 
{
    double angle = rotvec.norm(); // 计算模长，表示旋转角度
    Eigen::Vector3d vec = rotvec.normalized(); // 归一化，表示旋转轴
    Eigen::AngleAxisd axis = Eigen::AngleAxisd(angle, vec);

    Eigen::Quaterniond Quat = Eigen::Quaterniond(axis);
    return Quat;
}

class PoseManifold : public ceres::Manifold {
public:
    PoseManifold() {}
    virtual ~PoseManifold() {}

    int AmbientDim() const { return 7; } // pos_x pos_y pos_z quat_x quat_y quat_z quat_w 
    int TangentDim() const { return 6; } // pos_x pos_y pos_z rot_x rot_y rot_z 

    virtual bool Plus(const double *x, const double *z, double *x_plus_z) const override {
        Eigen::Map<const Eigen::Vector3d> pos(x);
        Eigen::Map<const Eigen::Quaterniond> quat(x + 3); // x y z w顺序，因此可以直接map

        Eigen::Map<const Eigen::Vector3d> delt_pos(z);
        Eigen::Map<const Eigen::Vector3d> delt_rotvec(z + 3);
        // 也可以用deltaQ函数 因为小角度近似 q2 = q1 * [1 1/2*w*del_t]
        Eigen::Quaterniond delt_quat = Rotvec2Quat(delt_rotvec);

        Eigen::Map<Eigen::Vector3d> ans_pos(x_plus_z);
        Eigen::Map<Eigen::Quaterniond> ans_rotvec(x_plus_z + 3);
        ans_pos = pos + delt_pos;
        // 注意1，这里用的是右乘，则jacobian应为右扰动
        // 注意2，如果利用delt_quat，sin与cos的定义更新四元数，注意半角轴的问题（QuaternionParameterization::Plus 操作的是半轴角）
        ans_rotvec = (quat * delt_quat).normalized();
        return true;
    }

    bool PlusJacobian(const double *x, double *jacobian) const override {
        Eigen::Map<Eigen::Matrix<double, 7, 6, Eigen::RowMajor>> jaco(jacobian);
        // topRows<6>() 获取矩阵的前 6 行（对应于 6 个自由度，即切空间的维度），设为单位阵
        // 意味着在流形上执行加法时，这 6 个自由度的变化与增量是线性相关的，变化量和增量保持一致
        jaco.topRows<6>().setIdentity();
        // 在流形上执行加法时，q的最后一维不受切空间上的变化影响，增量没有改变这一维
        jaco.bottomRows<1>().setZero();

        return true;
    }
};

Eigen::Matrix3d Antisymmetric(const Eigen::Vector3d &rawVector) {
    Eigen::Matrix3d Antisymmetric;

    Antisymmetric(0,0) = 0;
    Antisymmetric(0,1) = -rawVector[2];
    Antisymmetric(0,2) = rawVector[1];

    Antisymmetric(1,0) = rawVector[2];
    Antisymmetric(1,1) = 0;
    Antisymmetric(1,2) = -rawVector[0];

    Antisymmetric(2,0) = -rawVector[1];
    Antisymmetric(2,1) = rawVector[0];
    Antisymmetric(2,2) = 0;
    
    return Antisymmetric;
}

template<typename T>
Eigen::Matrix<typename T::Scalar, 4, 4> QRight(const Eigen::QuaternionBase<T>& q) {
    Eigen::Matrix<typename T::Scalar, 4, 4> m;
    // q.w() * Eigen::Matrix<typename Derived::Scalar, 3, 3>::Identity() - skewSymmetric(q.vec())
    m << q.w(), -q.x(), -q.y(), -q.z(),
         q.x(),  q.w(), -q.z(),  q.y(),
         q.y(),  q.z(),  q.w(), -q.x(),
         q.z(), -q.y(),  q.x(),  q.w();
    return m;
}

template<typename T>
Eigen::Matrix<typename T::Scalar, 4, 4> QLeft(const Eigen::QuaternionBase<T>& q) {
    Eigen::Matrix<typename T::Scalar, 4, 4> m;
    // q.w() * Eigen::Matrix<typename Derived::Scalar, 3, 3>::Identity() + skewSymmetric(q.vec())
    m << q.w(), -q.x(), -q.y(), -q.z(),
         q.x(),  q.w(),  q.z(), -q.y(),
         q.y(), -q.z(),  q.w(),  q.x(),
         q.z(),  q.y(), -q.x(),  q.w();
    return m;
}

struct PoseGraph_Param {
    int id;
    double p[3];
    // x y z w
    double q[4];

    PoseGraph_Param(int x, Eigen::Vector3d p, Eigen::Quaterniond q):id(x) {
        this->p[0] = p.x();
        this->p[1] = p.y();
        this->p[2] = p.z();
        Eigen::Quaterniond quat = q.normalized();
        this->q[0] = quat.x();
        this->q[1] = quat.y();
        this->q[2] = quat.z();
        this->q[3] = quat.w();
    }
};

struct PoseGraph_Measurement {
    int id1, id2;
    Eigen::Vector3d p;
    Eigen::Quaterniond q;
    Matrix6d info;

    PoseGraph_Measurement(int x, int y, Eigen::Vector3d p, Eigen::Quaterniond q, double info_ele[]):id1(x), id2(y), p(p) {
        this->q = q.normalized();

        this->info.setZero();
        for(int i = 0; i < this->info.rows(); i++){
            for(int j = i; j < this->info.cols(); j++){
                this->info(i, j) = info_ele[i * this->info.cols() + j];
            }
        }
        this->info += this->info.transpose();
    }
};

class PoseGraph_Vertex: public ceres::SizedCostFunction<6, 3, 4, 3, 4>{
public:
    PoseGraph_Vertex(PoseGraph_Measurement m):_posegraph_measurement(m) {}
    // PoseGraph_Vertex(const PoseGraph_Vertex& other) : _posegraph_measurement(other._posegraph_measurement) {}

    virtual bool Evaluate(const double *const *parameters, double *residuals, double **jacobians) const override {
        Eigen::Map<const Eigen::Vector3d> pos1(parameters[0]);
        Eigen::Quaterniond quat1(parameters[1][3], parameters[1][0], parameters[1][1], parameters[1][2]);
        Eigen::Map<const Eigen::Vector3d> pos2(parameters[2]);
        Eigen::Quaterniond quat2(parameters[3][3], parameters[3][0], parameters[3][1], parameters[3][2]);

        Eigen::Map<Vector6d> error(residuals);
        error.block(0, 0, 3, 1) = (quat1.toRotationMatrix()).inverse() * (pos2 - pos1) - _posegraph_measurement.p;
        error.block(3, 0, 3, 1) = 2 * (_posegraph_measurement.q * quat2.inverse() * quat1).vec();
        error = _posegraph_measurement.info * error;
        
        if(jacobians) {
            if(jacobians[0]) {
                Eigen::Map<Eigen::Matrix<double, 6, 3, Eigen::RowMajor>> j0(jacobians[0]);
                j0.setZero();
                j0.block(0, 0, 3, 3) = -quat1.toRotationMatrix().inverse();
                j0 = _posegraph_measurement.info * j0;
            }
            if(jacobians[1]) {
                Eigen::Map<Eigen::Matrix<double, 6, 4, Eigen::RowMajor>> j1(jacobians[1]);
                j1.setZero();
                j1.block(0, 0, 3, 3) = Antisymmetric(quat1.toRotationMatrix().inverse() * (pos2 - pos1));

                Eigen::Quaterniond q1 = quat1.inverse() * quat2;
                Eigen::Quaterniond q2 = _posegraph_measurement.q.inverse();
                Eigen::Matrix<double, 4, 4> R_q = QRight(q1);
                Eigen::Matrix<double, 4, 4> L_q = QLeft(q2);
                j1.block(3, 0, 3, 3) = -(L_q * R_q).bottomRightCorner<3, 3>(); // 只取四元数虚数 所以取右下角3*3

                j1 = _posegraph_measurement.info * j1;
            }
            if(jacobians[2]) {
                Eigen::Map<Eigen::Matrix<double, 6, 3, Eigen::RowMajor>> j2(jacobians[2]);
                j2.setZero();
                j2.block(0, 0, 3, 3) = quat1.toRotationMatrix().inverse();

                j2 = _posegraph_measurement.info * j2;
            }
            if(jacobians[3]) {
                Eigen::Map<Eigen::Matrix<double, 6, 4, Eigen::RowMajor>> j3(jacobians[3]);
                j3.setZero();
                Eigen::Quaterniond q1 = _posegraph_measurement.q * quat2.inverse() * quat1;
                j3.block(3, 0, 3, 3) = (QLeft(q1)).bottomRightCorner<3, 3>();

                j3 = _posegraph_measurement.info * j3;
            }
        }
        return true;
    }

    void getId(int &id1, int &id2) {
        id1 = _posegraph_measurement.id1;
        id2 = _posegraph_measurement.id2;
    }
private:
    PoseGraph_Measurement _posegraph_measurement;
};

int main(int argc, char **argv) {
    vector<PoseGraph_Param> paramlist;
    ceres::Problem problem;

    ifstream fin("/home/byh/Projects/slambook2/ch10/sphere.g2o");
    if(!fin) {
        cerr << "cannot find sphere.g2o" << endl;
        return -1;
    }
    string name;
    int id1, id2;
    double pos_quat[7];
    double info_ele[6 + 5 + 4 + 3 + 2 + 1];
    while(!fin.eof()) {
        fin >> name;
        if (name == "VERTEX_SE3:QUAT") {
            fin >> id1;
            for(int i = 0; i < 7 && fin.good(); i++) {
                fin >> pos_quat[i];
            }
            PoseGraph_Param param(id1, Eigen::Vector3d(pos_quat[0], pos_quat[1], pos_quat[2]),
                                    Eigen::Quaterniond(pos_quat[6], pos_quat[3], pos_quat[4], pos_quat[5]));
            paramlist.emplace_back(param);


        }
        else if(name == "EDGE_SE3:QUAT") {
            fin >> id1 >> id2;
            for(int i = 0; i < 7 && fin.good(); i++) {
                fin >> pos_quat[i];
            }
            for(int i = 0; i < (6 + 5 + 4 + 3 + 2 + 1) && fin.good(); i++) {
                fin >> info_ele[i];
            }
            PoseGraph_Measurement m(id1, id2, Eigen::Vector3d(pos_quat[0], pos_quat[1], pos_quat[2]),
                                    Eigen::Quaterniond(pos_quat[6], pos_quat[3], pos_quat[4], pos_quat[5]), info_ele);
            ceres::CostFunction *costfunc = new PoseGraph_Vertex(m);

            if(paramlist[id1].id != id1 || paramlist[id2].id != id2) {
                std::cerr << "Error: id1 or id2 not found" << std::endl;
                return -1;
            }

            ceres::LossFunction *loss_function = new ceres::HuberLoss(1.0);
            problem.AddResidualBlock(costfunc, loss_function, paramlist[id1].p, paramlist[id1].q, paramlist[id2].p, paramlist[id2].q);
        }
        if(!fin.good()) {
            break;
        }
    }
    fin.close();

    ceres::Solver::Summary summary;
    ceres::Solver::Options options;
    options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
    options.minimizer_progress_to_stdout = true;
    options.num_threads = 8;

    ceres::Solve(options, &problem, &summary);

    cout << summary.FullReport() << endl;

    std::ofstream txt("/home/byh/Projects/slambook2/ch10/sphere_result.g2o");
    for( int i = 0; i < paramlist.size(); i++ )
    {
        txt << "VERTEX_SE3:QUAT" << ' ';
        txt << i << ' ';
        txt << paramlist[i].p[0] << ' ' << paramlist[i].p[1] << ' ' << paramlist[i].p[2] << ' ' ;
        txt << paramlist[i].q[0] << ' ' << paramlist[i].q[1] << ' ' << paramlist[i].q[2] << ' ' << paramlist[i].q[3] << endl;
    }
    txt.close();

    return 0;
}
