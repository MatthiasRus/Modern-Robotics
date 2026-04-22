#pragma once
#include <Eigen/Dense>
#include <vector>
#include <cmath>
#include <memory>
#include <utility>
#include <iostream>
#include <limits>

using Vector6d  =  Eigen::Matrix<double,6,1>;
using Matrix6d  =  Eigen::Matrix<double,6,6>;
using Vector3d  =  Eigen::Matrix<double,3,1>;
using Matrix4d  =  Eigen::Matrix4d;
using Matrix3d  =  Eigen::Matrix3d;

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


// Base Class kinda pure Virtual
struct JointBase{
    Vector3d  q;
    char type; 
    virtual Matrix4d  ScrewMatrix()  const = 0;
    virtual ~JointBase() = default; 
};

struct RevoluteJoint : JointBase {
    Vector3d omega;
    Matrix4d ScrewMatrix() const override {
        
        Matrix4d  S = ZERO4;
        Matrix3d  W = SkewMatrix<double>(omega);
        Vector3d  V = Velocity(omega,q);
        S.block<3,3>(0,0)   =     W;
        S.block<3,1>(0,3)   =     V;
        return S;
   };
    
};


struct PrismaticJoint : JointBase{
    Vector3d v;

    Matrix4d ScrewMatrix() const override {
        // w is 0 
        Matrix4d S = ZERO4;
        S.block<3,1>(0,3) = v;
        return S; 
    };
};

struct RobotArm{
    std::vector<std::unique_ptr<JointBase>> joints;
    Matrix4d M = IDENTITY4; 

    RobotArm(Matrix4d home) : M(std::move(home)){};

    void addRevoluteJoint(Vector3d omega, Vector3d q){
        auto joint = std::make_unique<RevoluteJoint>();
        joint->omega = omega;
        joint->q = q;
        joint->type = 'R';
        joints.push_back(std::move(joint));    
    };

    // Delete copy
    RobotArm(const RobotArm&) = delete;
    RobotArm& operator=(const RobotArm&) = delete;

    //Allow moving
    RobotArm(RobotArm&&) = default;
    RobotArm& operator=(RobotArm&&) = default;

    RobotArm() = default;
};
