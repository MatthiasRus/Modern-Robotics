#include "utils.hpp"
#include "SerialPort.hpp"
#include "kinematics.hpp"
#include <iostream>

int main(void){
        Matrix4d S = IDENTITY4;

        Matrix4d M;
        Eigen::RowVector4d LowerRow;
        LowerRow<<0,0,0,1;        
        Matrix3d R = Matrix3d::Identity();
        Vector3d P;
        P<<0,0,0.44;
        M.block<3,3>(0,0) = R;
        M.block<3,1>(0,3) = P;
        M.block<1,4>(3,0) = LowerRow;

        std::vector<double>  thetas = {0, 0, 0, 0,0};
        RobotArm robot;
        robot.M = M;
        
        robot.addRevoluteJoint({0, 0, 1},{0, 0, 0.073});
        robot.addRevoluteJoint({0, 1, 0},{0, 0, 0.095});
        robot.addRevoluteJoint({0, 1, 0},{0, 0, 0.200});
        robot.addRevoluteJoint({0, 1, 0},{0, 0, 0.345});
        robot.addRevoluteJoint({1, 0, 0},{0, 0, 0.410});
        S = FK(robot, thetas);
        std::cout<<"The Forward Kinematics resulted ...\n"<<S<<std::endl; 
      
        
        Eigen::MatrixXd Jacobian = JacobianSpace(robot.joints,thetas);
        std::cout<<"The Jacobian Matrix resulted ....\n"<<Jacobian<<std::endl;

        Vector3d w;
        w << 2,3,54;
        auto S_double = SkewMatrix<double>(w);
        auto S_float  = SkewMatrix<float>(w.cast<float>());
        std::cout<<"Cloud wanna check if the these are same "<<S_double<<" and "<<S_float<<std::endl;

        SerialPort port = SerialPort("/dev/ttyACM0",115'200);
        port.send("$Hello");

        std::string response = port.receive();
        std::cout<<"The stm32 receieved ..." << response<<std::endl;
        return 0;
}