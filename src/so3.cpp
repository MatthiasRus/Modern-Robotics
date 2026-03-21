#include "so3.hpp"
 
Vector3d Velocity(const Vector3d &w, const Vector3d &q){

    Vector3d  v  =  -w.cross(q);
    return v;
}

Vector3d skewToVector(const Matrix3d &skew){
    return Vector3d(skew(2,1), skew(0,2), skew(1,0));
}

std::vector<Matrix4d> ScrewAxis(const std::vector<std::unique_ptr<JointBase>> &joints){
    std::vector<Matrix4d> Screws;

    for (const auto& joint : joints){
      Screws.push_back(joint->ScrewMatrix()); 
    } 
    return Screws;
}