#pragma once
#include "utils.hpp"

Eigen::Matrix3d SkewMatrix(const Eigen::Vector3d &w);
Eigen::Vector3d Velocity(const Eigen::Vector3d &w, const Eigen::Vector3d &q);
Eigen::Vector3d skewToVector(const Eigen::Matrix3d &skew);
std::vector<Eigen::Matrix4d> ScrewAxis(const std::vector<Joint> &joints);
