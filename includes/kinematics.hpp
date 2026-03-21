#pragma once
#include "utils.hpp"
Eigen::Matrix4d SpaceTransformation(const std::vector<Eigen::Matrix4d> &Screws, const std::vector<double> &thetas);
Matrix6d AdjointMatrix(const Eigen::Matrix4d &T);
Eigen::MatrixXd JacobianSpace(const std::vector<Joint> &joints, const std::vector<double> &thetas);
Eigen::Matrix4d FK(const Eigen::Matrix4d &M, const std::vector<Joint> &joints, const std::vector<double> &thetas);
