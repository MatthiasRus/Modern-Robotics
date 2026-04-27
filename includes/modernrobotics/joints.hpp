#pragma once
#include "types.hpp"

// Base Class pure Virtual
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

struct Link{
    double m = 1.0;
    Matrix3d I = IDENTITY3;
};
