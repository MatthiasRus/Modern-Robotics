#pragma once
#include "types.hpp"
#include "joints.hpp"
#include <vector>
#include <memory>

class RobotArm{
    public:
    std::vector<std::unique_ptr<JointBase>> joints;
    Matrix4d M_ = IDENTITY4;
    std::vector<Link> links;

    RobotArm(Matrix4d home) : M_(std::move(home)){};

    void addRevoluteJoint(Vector3d w, Vector3d q);
    void addPrismaticJoint(Vector3d v);

    Matrix4d HomogeneousTransformation(const std::vector<Matrix4d> &Screws, const Eigen::VectorXd &thetas)const;
    Matrix6d AdjointMatrix(const Matrix4d &T)const;

    Eigen::MatrixXd JacobianSpace(const Eigen::VectorXd &thetas)const;
    Eigen::MatrixXd JacobianBody(const Eigen::VectorXd &thetas)const;

    Matrix4d FKSpace( const Eigen::VectorXd &thetas)const;
    Matrix4d FKBody(const Eigen::VectorXd &thetas)const;

    std::pair<Eigen::VectorXd, bool> IKBody(
            const Matrix4d &T,const std::vector<double> &jointState,
            const double ew, const double ev)const;
    Eigen::VectorXd IKVelocity(const Eigen::VectorXd &Vd, const Eigen::VectorXd &JS)const;

    RobotArm(const RobotArm&) = delete;
    RobotArm& operator=(const RobotArm&)  = delete;

    RobotArm(RobotArm&&) = default;
    RobotArm& operator=(RobotArm&&)  = default;
    
    RobotArm() = default;
};