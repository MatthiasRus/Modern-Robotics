#pragma once
#include "utils.hpp"
Matrix4d HomogeneousTransformation(const std::vector<Matrix4d> &Screws, const Eigen::VectorXd &thetas);
Matrix6d AdjointMatrix(const Matrix4d &T);
Eigen::MatrixXd JacobianSpace(const std::vector<std::unique_ptr<JointBase>> &joints, const Eigen::VectorXd &thetas);
Eigen::MatrixXd JacobianBody(const std::vector<std::unique_ptr<JointBase>> &joints, const Eigen::VectorXd &thetas);
Matrix4d FKSpace(const RobotArm &robot, const Eigen::VectorXd &thetas);
Matrix4d FKBody(const RobotArm &robot, const Eigen::VectorXd &thetas);
std::pair<Eigen::VectorXd, bool> IKBody(const RobotArm &robot, const Matrix4d &T,const std::vector<double> &jointState, const double ew, const double ev);
Eigen::VectorXd IKVelocity(const RobotArm &robot,const Eigen::VectorXd &Vd, const Eigen::VectorXd &JS);