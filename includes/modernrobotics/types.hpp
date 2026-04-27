#pragma once
#include <Eigen/Dense>
#include <limits>

using Vector6d  =  Eigen::Matrix<double,6,1>;
using Matrix6d  =  Eigen::Matrix<double,6,6>;
using Vector3d  =  Eigen::Matrix<double,3,1>;
using Matrix4d  =  Eigen::Matrix4d;
using Matrix3d  =  Eigen::Matrix3d;

#define IDENTITY3        Eigen::Matrix3d::Identity()
#define IDENTITY4        Eigen::Matrix4d::Identity()
#define ZERO3            Eigen::Matrix3d::Zero()
#define ZERO4            Eigen::Matrix4d::Zero()
#define epsilon          std::numeric_limits<double>::epsilon() 

template<typename Scalar>

Eigen::Matrix<Scalar,3,3> SkewMatrix(const Eigen::Matrix<Scalar, 3,1> &w){
    Eigen::Matrix<Scalar,3,3> S;
    S<<         0, -w[2] , w[1],
                w[2] , 0,  -w[0],
               -w[1] ,w[0], 0 ;
   return S; 
};

Vector3d Velocity(const Vector3d& w, const Vector3d& q);


