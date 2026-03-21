#pragma once
#include "utils.hpp"
Eigen::Matrix3d RotationMatrix(const Eigen::Matrix3d &skewMatrix, const double theta);
Eigen::Matrix3d RotationInverse(const Eigen::Matrix3d &rotationMatrix);

Eigen::Matrix3d MatrixLog(const Eigen::Matrix3d &rotationMatrix, const double theta);
Eigen::Vector3d PositionVector(const Eigen::Matrix3d &skewMatrix, const double theta, const Eigen::Vector3d &Velocity);
Eigen::Matrix4d MatrixExp6(const Eigen::Matrix4d &S, const double theta);