#include "se3.hpp"

Eigen::Matrix3d RotationMatrix(const Eigen::Matrix3d &skewMatrix, const double theta){

    Eigen::Matrix3d Identity = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d Rot  = Identity + std::sin(theta) * skewMatrix + (1 - std::cos(theta)) * (skewMatrix*skewMatrix);
    return Rot;
}

Eigen::Matrix3d RotationInverse(const Eigen::Matrix3d &rotationMatrix){
    return rotationMatrix.transpose();
}

Eigen::Vector3d PositionVector(const Eigen::Matrix3d &skewMatrix, const double theta,const Eigen::Vector3d &Velocity){
    
    Eigen::Matrix3d Identity = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d G    = Identity * theta + (1 - std::cos(theta)) * skewMatrix + (theta-std::sin(theta)) * (skewMatrix*skewMatrix);
    Eigen::Vector3d P    = G * Velocity;
    return P;

}


Eigen::Matrix3d MatrixLog(const Eigen::Matrix3d &rotationMatrix, const double theta){
    // if (theta == 0.0){
    //     return 1;
    // }
    Eigen::Matrix3d  RotT = RotationInverse(rotationMatrix);
    Eigen::Matrix3d  skewMatrix = (rotationMatrix - RotT) *(1.0 / (2.0 * std::sin(theta)));
    return skewMatrix; 
}


Eigen::Matrix4d MatrixExp6(const Eigen::Matrix4d &S, const double theta){

    Eigen::Matrix3d skewMatrix = S.block<3,3>(0,0);
    Eigen::Vector3d Velocity  = S.block<3,1>(0,3);

    Eigen::Matrix3d Rot  = RotationMatrix(skewMatrix, theta);

    Eigen::Vector3d P    = PositionVector(skewMatrix,theta,Velocity);

    Eigen::Matrix4d Exp6 = Eigen::Matrix4d::Identity();
    Exp6.block<3,3>(0,0) = Rot;
    Exp6.block<3,1>(0,3) = P;


    return Exp6;

}