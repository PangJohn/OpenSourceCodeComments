#ifndef SnavelyReprojection_H
#define SnavelyReprojection_H

#include <iostream>
#include "ceres/ceres.h"
#include "rotation.h"

class SnavelyReprojectionError {
public:
    SnavelyReprojectionError(double observation_x, double observation_y) : observed_x(observation_x),
                                                                           observed_y(observation_y) {}

    template<typename T>
    bool operator()(const T *const camera,
                    const T *const point,
                    T *residuals) const {
        // camera[0,1,2] are the angle-axis rotation
        T predictions[2];
        CamProjectionWithDistortion(camera, point, predictions);
        // 残差：根据顶点（待优化的相机位姿和路标）得到的像素坐标 - 观测像素坐标
        residuals[0] = predictions[0] - T(observed_x);
        residuals[1] = predictions[1] - T(observed_y);

        return true;
    }

    // camera : 9 dims array
    // [0-2] : angle-axis rotation
    // [3-5] : translateion
    // [6-8] : camera parameter, [6] focal length, [7-8] second and forth order radial distortion
    // point : 3D location.
    // predictions : 2D predictions with center of the image plane.
    template<typename T>
    // 相机（顶点 待优化） 路标（顶点 待优化）残差（边）
    static inline bool CamProjectionWithDistortion(const T *camera, const T *point, T *predictions) {
        // Rodrigues' formula
        T p[3];
        AngleAxisRotatePoint(camera, point, p);
        // camera[3,4,5] are the translation
        p[0] += camera[3];
        p[1] += camera[4];
        p[2] += camera[5];
        // 以上操作把路标point转到了相机坐标系下

        // Compute the center fo distortion
        // 投至归一化平面
        T xp = -p[0] / p[2];
        T yp = -p[1] / p[2];

        // Apply second and fourth order radial distortion
        const T &l1 = camera[7];
        const T &l2 = camera[8];

        T r2 = xp * xp + yp * yp;
        T distortion = T(1.0) + r2 * (l1 + l2 * r2);
        // distortion * xp和distortion * yp是去畸变前的原始像素坐标

        const T &focal = camera[6];
        // 去畸变前的原始像素坐标*焦距focal，为最终的像素坐标
        predictions[0] = focal * distortion * xp;
        predictions[1] = focal * distortion * yp;

        return true;
    }

    // 类的外部可以直接调用Create来把代价函数放入Problem
    static ceres::CostFunction *Create(const double observed_x, const double observed_y) {
        // 2是残差维度 9是顶点相机位姿（角轴3 平移3 焦距1 畸变2）维度 3是路标point维度
        return (new ceres::AutoDiffCostFunction<SnavelyReprojectionError, 2, 9, 3>( // AutoDiffCostFunction会在每次迭代中调用重载的类中的()运算符
            new SnavelyReprojectionError(observed_x, observed_y)));
    }

private:
    double observed_x;
    double observed_y;
};

#endif // SnavelyReprojection.h

