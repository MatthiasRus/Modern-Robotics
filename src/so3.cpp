#include "so3.hpp"

Eigen::Matrix3d SkewMatrix(const Eigen::Vector3d &w){
    Eigen::Matrix3d skewMatrix;
    skewMatrix<< 0, -w[2] , w[1],
                w[2] , 0,  -w[0],
               -w[1] ,w[0], 0 ;
    
    return skewMatrix;

}

Eigen::Vector3d Velocity(const Eigen::Vector3d &w, const Eigen::Vector3d &q){

    Eigen::Vector3d  v  =  -w.cross(q);
    return v;
}

Eigen::Vector3d skewToVector(const Eigen::Matrix3d &skew){
    return Eigen::Vector3d(skew(2,1), skew(0,2), skew(1,0));
}

std::vector<Eigen::Matrix4d> ScrewAxis(const std::vector<Joint> &joints){
    std::vector<Eigen::Matrix4d> Screws;

    for (size_t i{0}; i<joints.size(); i++){
        Eigen::Matrix3d skewMatrix = SkewMatrix(joints[i].omega);
        Eigen::Vector3d  v  =  Velocity(joints[i].omega, joints[i].q);
        Eigen::Matrix4d  S = Eigen::Matrix4d::Zero(); 

        S.block<3,3>(0,0) = skewMatrix;
        S.block<3,1>(0,3) = v;
        Screws.push_back(S);
    } 
    return Screws;
}