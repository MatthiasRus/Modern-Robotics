#include "kinematics.hpp"
#include "se3.hpp"
#include "so3.hpp"

Matrix4d HomogeneousTransformation(const std::vector<Matrix4d> &Screws, const Eigen::VectorXd &thetas){
    Matrix4d T = IDENTITY4;
    size_t n = thetas.size();

    for (size_t i{0} ; i < n;i++){
        T  *= MatrixExp6(Screws[i], thetas[i]);
    }

return T;
}


Matrix6d AdjointMatrix(const Matrix4d &T){
    Vector3d P = T.block<3,1>(0,3);
    Matrix3d R = T.block<3,3>(0,0);

    Matrix3d skewPosition = SkewMatrix(P);
    Matrix6d adj;

    adj.block<3,3>(0,0) = R;
    adj.block<3,3>(0,3) = Matrix3d::Zero();
    adj.block<3,3>(3,0) = skewPosition * R;
    adj.block<3,3>(3,3) = R;
    
    return adj;
}

Eigen::MatrixXd JacobianSpace(const std::vector<std::unique_ptr<JointBase>> &joints, const Eigen::VectorXd &thetas){
    Matrix4d T = IDENTITY4;
    std::vector<Matrix4d> Screws = ScrewAxis(joints);
    size_t n = thetas.size();
    Eigen::MatrixXd JacobianMatrix(6, n);
    for (size_t i{0} ; i < n; i++){
            Vector3d w = skewToVector(Screws[i].block<3,3>(0,0));
            Vector3d v = Screws[i].block<3,1>(0,3);
            Vector6d twist;
            twist<<w,v;
            
            // std::cout << "Twist " << i << ": " << twist.transpose() << std::endl;
           
            // Jacobian Impelemntation this fucntion is doing over what it is intended to do
            JacobianMatrix.block<6,1>(0,i) = AdjointMatrix(T) * twist;
            T  *= MatrixExp6(Screws[i],thetas[i]);
        }

        return JacobianMatrix;
}

Eigen::MatrixXd JacobianBody(const std::vector<std::unique_ptr<JointBase>> &joints, const Eigen::VectorXd &thetas){
    Matrix4d T = IDENTITY4;
    std::vector<Matrix4d> Screws = ScrewAxis(joints);
    int n = thetas.size();
    Eigen::MatrixXd JacobianMatrix(6,n);

    for(int i{n - 1}; i>=0; i--){
        Vector3d w = skewToVector(Screws[i].block<3,3>(0,0));
        Vector3d v = Screws[i].block<3,1>(0,3);
        Vector6d twist;
        twist<<w,v;

        JacobianMatrix.block<6,1>(0,i) = AdjointMatrix(T) * twist;
        T *= MatrixExp6(Screws[i], -1 * thetas[i]);
    }

    return JacobianMatrix;
}

Matrix4d FKBody(const RobotArm &robot, const Eigen::VectorXd &thetas){
    Matrix4d ForwardKinematics;
    std::vector<Matrix4d> Screws = ScrewAxis(robot.joints);
    Matrix4d T = HomogeneousTransformation(Screws, thetas);
    ForwardKinematics = robot.M * T;
    return ForwardKinematics;
}

Matrix4d FKSpace( const RobotArm &robot, const Eigen::VectorXd &thetas){
    Matrix4d ForwardKinematics;
    std::vector<Matrix4d> Screws = ScrewAxis(robot.joints);
    Matrix4d T = HomogeneousTransformation(Screws, thetas);
    ForwardKinematics = T * robot.M;
    return ForwardKinematics;
}


std::pair<Eigen::VectorXd, bool> IKBody(const RobotArm &robot, const Matrix4d &T,const std::vector<double> &jointState, const double ew, const double ev){
    Eigen::VectorXd JS = Eigen::VectorXd::Map(jointState.data(), jointState.size());
    const int MAX_ITERATION = 1'000'000;
    int safetyCounter = 0;

    double wb = 1'000.0 , wv = 1'000.0;

   

    while((wb > ew || wv > ev) && (++safetyCounter < MAX_ITERATION)){
        Eigen::MatrixXd J = JacobianBody(robot.joints, JS);
        Matrix4d FK = FKBody(robot, JS); // FK is Tsb we need T^-1sb
        FK = TransformInverse(FK);
        Matrix4d error = FK * T;
        Matrix4d Screw = MatrixLogT(error);
        Vector3d vel = Screw.block<3,1>(0,3);
        Vector3d omega = skewToVector(Screw.block<3,3>(0,0));

        wb = omega.norm();
        wv = vel.norm();
        Vector6d Vd;
        Vd.block<3,1>(0,0) = omega;
        Vd.block<3,1>(3,0) = vel;

        Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
        Eigen::MatrixXd JPinv = svd.solve(Eigen::MatrixXd::Identity(J.rows() ,J.rows()));

        JS += JPinv * Vd;
        
    }
    std::pair<Eigen::VectorXd, bool> IKResult;
    bool success = (safetyCounter < MAX_ITERATION);

    IKResult = {JS, success};

    return IKResult;
}

Eigen::VectorXd IKVelocity(const RobotArm &robot,const Eigen::VectorXd &Vd, const Eigen::VectorXd &JS){
    Eigen::MatrixXd J = JacobianBody(robot.joints, JS);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::MatrixXd JPinv = svd.solve(Eigen::MatrixXd::Identity(J.rows(), J.rows()));

    return JPinv * Vd;
}