#include "modernrobotics/math.hpp"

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

Matrix3d RotationMatrix(const Matrix3d &skewMatrix, const double theta){

    Matrix3d Identity = Matrix3d::Identity();
    Matrix3d Rot  = Identity + std::sin(theta) * skewMatrix + (1 - std::cos(theta)) * (skewMatrix*skewMatrix);
    return Rot;
}

Matrix3d RotationInverse(const Matrix3d &rotationMatrix){
    return rotationMatrix.transpose();
}

Matrix4d TransformInverse(const Matrix4d &TMatrix){
    Matrix4d TInv = IDENTITY4; 
    // T^{-1} = [R^T, -R^T * p]
    TInv.block<3,3>(0,0) = RotationInverse(TMatrix.block<3,3>(0,0));
    TInv.block<3,1>(0,3) = -1*RotationInverse(TMatrix.block<3,3>(0,0)) * TMatrix.block<3,1>(0,3);
    return TInv;
}

Vector3d PositionVector(const Matrix3d &skewMatrix, const double theta,const Vector3d &Velocity){
    
    Matrix3d Identity = Matrix3d::Identity();
    Matrix3d G    = Identity * theta + (1 - std::cos(theta)) * skewMatrix + (theta-std::sin(theta)) * (skewMatrix*skewMatrix);
    Vector3d P    = G * Velocity;
    return P;

}


Matrix3d MatrixLogR(const Matrix3d &R, const double theta){
    if (theta <= epsilon) return Matrix3d::Identity();

    double thetaDeg = (theta * 180.0) / M_PI;

    if (175.0 <= thetaDeg && thetaDeg <= 185.0){
        Vector3d col;
        col<<R(0,2), R(1,2), R(2,2) + 1;
        col *= 1.0 * std::sqrt(2*(1+R(2,2)));
        return SkewMatrix(col);
        
    }
    Matrix3d  RotT = RotationInverse(R);
    Matrix3d  skewMatrix = (R - RotT) *(1.0 / (2.0 * std::sin(theta)));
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

Matrix4d MatrixLogT(const Matrix4d &T){
        Matrix3d R = T.block<3,3>(0,0);
        Vector3d P = T.block<3,1>(0,3);
        const double traceR = R(0,0) + R(1,1) + R(2,2);
        const double theta = std::acos((traceR - 1) / 2.0);
        
        if (theta <= epsilon) return ZERO4;
        Matrix3d skewMatrix = MatrixLogR(R, theta);
        
        Matrix3d I = Matrix3d::Identity(); 
        Matrix3d GInv = (1.0 / theta) * I - 0.5 * skewMatrix +((1.0/ theta) - 0.5 * (1.0 / std::tan(theta/2.0)))*(skewMatrix * skewMatrix) ;

        Vector3d vel = GInv * P;
        Matrix4d Screw;
        Screw.block<3,3>(0,0) = skewMatrix;
        Screw.block<3,1>(0,3) = vel;

        return Screw; 
}