#include "kinematics.hpp"
#include "se3.hpp"
#include "so3.hpp"

Eigen::Matrix4d SpaceTransformation(const std::vector<Eigen::Matrix4d> &Screws, const std::vector<double> &thetas){
    Eigen::Matrix4d T = IDENTITY4;

    for (size_t i{0} ; i < thetas.size();i++){
        T  *= MatrixExp6(Screws[i], thetas[i]);
    }

return T;
}

Matrix6d AdjointMatrix(const Eigen::Matrix4d &T){
    Eigen::Vector3d P = T.block<3,1>(0,3);
    Eigen::Matrix3d R = T.block<3,3>(0,0);

    Eigen::Matrix3d skewPosition = SkewMatrix(P);
    Matrix6d adj;

    adj.block<3,3>(0,0) = R;
    adj.block<3,3>(0,3) = Eigen::Matrix3d::Zero();
    adj.block<3,3>(3,0) = skewPosition * R;
    adj.block<3,3>(3,3) = R;
    
    return adj;
}

Eigen::MatrixXd JacobianSpace(const std::vector<Joint> &joints, const std::vector<double> &thetas){
    Eigen::Matrix4d T = IDENTITY4;
    std::vector<Eigen::Matrix4d> Screws = ScrewAxis(joints);
    size_t n = thetas.size();
    Eigen::MatrixXd JacobianMatrix(6, n);
    for (size_t i{0} ; i < n; i++){
            Eigen::Vector3d w = skewToVector(Screws[i].block<3,3>(0,0));
            Eigen::Vector3d v = Screws[i].block<3,1>(0,3);
            Vector6d twist;
            twist<<w,v;
            
            // std::cout << "Twist " << i << ": " << twist.transpose() << std::endl;
           
            // Jacobian Impelemntation this fucntion is doing over what it is intended to do
            JacobianMatrix.block<6,1>(0,i) = AdjointMatrix(T) * twist;
            T  *= MatrixExp6(Screws[i],thetas[i]);
        }

        return JacobianMatrix;
}

Eigen::Matrix4d FK(const Eigen::Matrix4d &M, const std::vector<Joint> &joints, const std::vector<double> &thetas){
    Eigen::Matrix4d ForwardKinematics;
    std::vector<Eigen::Matrix4d> Screws = ScrewAxis(joints);
    Eigen::Matrix4d T = SpaceTransformation(Screws, thetas);
    ForwardKinematics = T * M;
    return ForwardKinematics;
}

