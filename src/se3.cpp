#include "se3.hpp"

Matrix3d RotationMatrix(const Matrix3d &skewMatrix, const double theta){

    Matrix3d Identity = Matrix3d::Identity();
    Matrix3d Rot  = Identity + std::sin(theta) * skewMatrix + (1 - std::cos(theta)) * (skewMatrix*skewMatrix);
    return Rot;
}

Matrix3d RotationInverse(const Matrix3d &rotationMatrix){
    return rotationMatrix.transpose();
}

Vector3d PositionVector(const Matrix3d &skewMatrix, const double theta,const Vector3d &Velocity){
    
    Matrix3d Identity = Matrix3d::Identity();
    Matrix3d G    = Identity * theta + (1 - std::cos(theta)) * skewMatrix + (theta-std::sin(theta)) * (skewMatrix*skewMatrix);
    Vector3d P    = G * Velocity;
    return P;

}


Matrix3d MatrixLog(const Matrix3d &rotationMatrix, const double theta){
    // if (theta == 0.0){
    //     return 1;
    // }
    Matrix3d  RotT = RotationInverse(rotationMatrix);
    Matrix3d  skewMatrix = (rotationMatrix - RotT) *(1.0 / (2.0 * std::sin(theta)));
    return skewMatrix; 
}


Matrix4d MatrixExp6(const Matrix4d &S, const double theta){

    Matrix3d skewMatrix = S.block<3,3>(0,0);
    Vector3d Velocity  = S.block<3,1>(0,3);

    Matrix3d Rot  = RotationMatrix(skewMatrix, theta);

    Vector3d P    = PositionVector(skewMatrix,theta,Velocity);

    Matrix4d Exp6 = Matrix4d::Identity();
    Exp6.block<3,3>(0,0) = Rot;
    Exp6.block<3,1>(0,3) = P;


    return Exp6;

}