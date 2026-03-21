#pragma once
#include "utils.hpp"

Vector3d skewToVector(const Matrix3d &skew);
std::vector<Matrix4d> ScrewAxis(const std::vector<std::unique_ptr<JointBase>> &joints);
