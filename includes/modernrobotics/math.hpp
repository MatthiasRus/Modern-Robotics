#pragma once
#include "types.hpp"
#include "joints.hpp"
#include <vector>
#include <memory>

Vector3d skewToVector(const Matrix3d &skew);
std::vector<Matrix4d> ScrewAxis(const std::vector<std::unique_ptr<JointBase>> &joints);

Matrix3d RotationMatrix(const Matrix3d &skewMatrix, const double theta);
Matrix3d RotationInverse(const Matrix3d &rotationMatrix);
Matrix4d TransformInverse(const Matrix4d &TMatrix);

Matrix3d MatrixLogR(const Matrix3d &rotationMatrix, const double theta);
Vector3d PositionVector(const Matrix3d &skewMatrix, const double theta, const Vector3d &Velocity);
Matrix4d MatrixExp6(const Matrix4d &S, const double theta);
Matrix4d MatrixLogT(const Matrix4d &T);