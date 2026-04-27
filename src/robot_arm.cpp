#include "modernrobotics/robot_arm.hpp"
#include "modernrobotics/math.hpp"

Matrix4d RobotArm::HomogeneousTransformation(const std::vector<Matrix4d> &Screws, const Eigen::VectorXd &thetas)const {
    Matrix4d T = IDENTITY4;
    size_t n = thetas.size();

    for (size_t i{0} ; i < n;i++){
        T  *= MatrixExp6(Screws[i], thetas[i]);
    }

return T;
}


Matrix6d RobotArm::AdjointMatrix(const Matrix4d &T)const {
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
void RobotArm::addRevoluteJoint(Vector3d w, Vector3d q){
    auto joint = std::make_unique<RevoluteJoint>();
    joint->omega = w;
    joint->q = q;
    joint->type = 'R';
    this->joints.push_back(std::move(joint)); 
   }

void RobotArm::addPrismaticJoint(Vector3d v){
    auto joint = std::make_unique<PrismaticJoint>();
    joint->v = v;
    joint->type = 'P';
    this->joints.push_back(std::move(joint));
}


Eigen::MatrixXd RobotArm::JacobianSpace(const Eigen::VectorXd &thetas)const{
    Matrix4d T = IDENTITY4;
    std::vector<Matrix4d> Screws = ScrewAxis(this->joints);
    size_t n = thetas.size();
    Eigen::MatrixXd JacobianMatrix(6, n);
    for (size_t i{0} ; i < n; i++){
            Vector3d w = skewToVector(Screws[i].block<3,3>(0,0));
            Vector3d v = Screws[i].block<3,1>(0,3);
            Vector6d twist;
            twist<<w,v;
            
            JacobianMatrix.block<6,1>(0,i) = AdjointMatrix(T) * twist;
            T  *= MatrixExp6(Screws[i],thetas[i]);
        }

        return JacobianMatrix;
}

Eigen::MatrixXd RobotArm::JacobianBody(const Eigen::VectorXd &thetas)const {
    Matrix4d T = IDENTITY4;
    std::vector<Matrix4d> Screws = ScrewAxis(this->joints);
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

Matrix4d RobotArm::FKBody(const Eigen::VectorXd &thetas)const{
    Matrix4d ForwardKinematics;
    std::vector<Matrix4d> Screws = ScrewAxis(this->joints);
    Matrix4d T = HomogeneousTransformation(Screws, thetas);
    ForwardKinematics = this->M_ * T;
    return ForwardKinematics;
}

Matrix4d RobotArm::FKSpace(const Eigen::VectorXd &thetas)const {
    Matrix4d ForwardKinematics;
    std::vector<Matrix4d> Screws = ScrewAxis(this->joints);
    Matrix4d T = HomogeneousTransformation(Screws, thetas);
    ForwardKinematics = T * this->M_;
    return ForwardKinematics;
}


std::pair<Eigen::VectorXd, bool> RobotArm::IKBody(const Matrix4d &T,const std::vector<double> &jointState, const double ew, const double ev)const{
    Eigen::VectorXd JS = Eigen::VectorXd::Map(jointState.data(), jointState.size());
    const int MAX_ITERATION = 1'000'000;
    int safetyCounter = 0;

    double wb = 1'000.0 , wv = 1'000.0;

   

    while((wb > ew || wv > ev) && (++safetyCounter < MAX_ITERATION)){
        Eigen::MatrixXd J = JacobianBody(JS);
        Matrix4d FK = FKBody(JS); // FK is Tsb we need T^-1sb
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

Eigen::VectorXd RobotArm::IKVelocity(const Eigen::VectorXd &Vd, const Eigen::VectorXd &JS)const{
    Eigen::MatrixXd J = JacobianBody(JS);
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(J, Eigen::ComputeThinU | Eigen::ComputeThinV);
    Eigen::MatrixXd JPinv = svd.solve(Eigen::MatrixXd::Identity(J.rows(), J.rows()));

    return JPinv * Vd;
}