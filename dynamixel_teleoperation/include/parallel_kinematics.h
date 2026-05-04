#ifndef PARALLEL_KINEMATICS_H_
#define PARALLEL_KINEMATICS_H_
#include <iostream>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Eigen>
#include <string.h>
Eigen::Vector3d parallel_inverse(Eigen::MatrixXd T);
Eigen::MatrixXd Jac_Velocity_calculation(Eigen::MatrixXd T);
Eigen::Matrix4d parallel_pose_calculate(Eigen::MatrixXd M1, Eigen::MatrixXd M2);
Eigen::Matrix4d needle_pose_calculate(Eigen::MatrixXd M1);
Eigen::Matrix4d base_pose_calculate(Eigen::MatrixXd M2);
Eigen::Matrix4d calibration_base2cam(Eigen::MatrixXd M3);
Eigen::Vector3d transR2RPY(Eigen::Matrix3d t,std::string xyz);
Eigen::MatrixXd Jac_Velocity_Calculation_Macro(double theta1, double theta2, Eigen::VectorXd er);
Eigen::Matrix4d base_pose_calculate_from_targer(Eigen::MatrixXd target, Eigen::MatrixXd parallel_pose);
Eigen::Matrix4d parallel_pose_calculate_from_target(Eigen::MatrixXd target_pose, Eigen::MatrixXd base_pose,Eigen::MatrixXd parallel_pose);
Eigen::MatrixXd Jac_Velocity(Eigen::MatrixXd JeP, Eigen::MatrixXd J, Eigen::MatrixXd base_pose);
#endif //
