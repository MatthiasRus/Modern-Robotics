#pragma once
#include "utils.hpp"
Matrix4d SpaceTransformation(const std::vector<Matrix4d> &Screws, const std::vector<double> &thetas);
Matrix6d AdjointMatrix(const Matrix4d &T);
Eigen::MatrixXd JacobianSpace(const std::vector<std::unique_ptr<JointBase>> &joints, const std::vector<double> &thetas);
Matrix4d FK(const RobotArm &robot, const std::vector<double> &thetas);
