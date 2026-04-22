#pragma once
#include "utils.hpp"
Matrix3d RotationMatrix(const Matrix3d &skewMatrix, const double theta);
Matrix3d RotationInverse(const Matrix3d &rotationMatrix);

Matrix3d MatrixLogR(const Matrix3d &rotationMatrix, const double theta);
Vector3d PositionVector(const Matrix3d &skewMatrix, const double theta, const Vector3d &Velocity);
Matrix4d MatrixExp6(const Matrix4d &S, const double theta);
Matrix4d MatrixLogT(const Matrix4d &T, const double theta);