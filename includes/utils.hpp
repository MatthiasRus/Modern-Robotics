#pragma once
#include <Eigen/Dense>
#include <vector>
#include <cmath>
#include <iostream>
using Vector6d  =  Eigen::Matrix<double,6,1>;
using Matrix6d  =  Eigen::Matrix<double,6,6>;
using Vector3d  =  Eigen::Matrix<double,3,1>;

#define IDENTITY4        Eigen::Matrix4d::Identity()

struct Joint{
    Vector3d omega;
    Vector3d q;
    char type;
};
