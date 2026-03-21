#pragma once
#include <Eigen/Dense>
#include <vector>
#include <cmath>

Eigen::Matrix4d ScrewAxis(Eigen::Vector3d &w ,Eigen::Vector3d &q );
Eigen::Matrix4d MatrixExp6(Eigen::Matrix4d &S, double theta);
Eigen::Matrix4d ForwardK(Eigen::Matrix4d &M, std::vector<Eigen::Matrix4d> &Screws, std::vector<double> &thetas);


