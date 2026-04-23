#include "utils.hpp"
#include "SerialPort.hpp"
#include "kinematics.hpp"
#include <iostream>
#include <cmath>

int main(void){
        Matrix4d S = IDENTITY4;

        Matrix4d M;
        Eigen::RowVector4d LowerRow;
        LowerRow<<0,0,0,1;        
        Matrix3d R;
        R<<  1, 0, 0,
             0,-1, 0,
             0, 0,-1;

        Vector3d P;
        P<<.469,0,.215;
        M.block<3,3>(0,0) = R;
        M.block<3,1>(0,3) = P;
        M.block<1,4>(3,0) = LowerRow;

        Eigen::VectorXd  thetas;
        thetas << 0.6732, -0.5184, 0.7802, -1.0961, 0.0;
        RobotArm robot{M};
        
        robot.addRevoluteJoint({0, 0, 1},{0, 0, 0});
        robot.addRevoluteJoint({0, 1, 0},{0.025, 0, 0.35});
        robot.addRevoluteJoint({0, 1, 0},{0.247, 0, 0.35});
        robot.addRevoluteJoint({0, 1, 0},{0.469, 0, 0.35});
        robot.addRevoluteJoint({0, 0, -1},{0.469, 0, 0.35});
        S = FKSpace(robot, thetas);
        std::cout<<"The Forward Kinematics resulted ...\n"<<S<<std::endl; 
        // std::cout<<"The Home Configurations is ...\n"<<M<<std::endl;
        
        // Eigen::MatrixXd Jacobian = JacobianSpace(robot.joints,thetas);
        // std::cout<<"The Jacobian Matrix resulted ....\n"<<Jacobian<<std::endl;

        // Vector3d w;
        // w << 2,3,54;
        // auto S_double = SkewMatrix<double>(w);
        // auto S_float  = SkewMatrix<float>(w.cast<float>());
        // std::cout<<"Just wanna check if the these are same "<<S_double<<" and "<<S_float<<std::endl;

        // SerialPort port = SerialPort("/dev/ttyACM0",115'200);
        // port.send("$Hello");

        // std::string response = port.receive();
        // std::cout<<"The stm32 receieved ..." << response<<std::endl;
        return 0;
}