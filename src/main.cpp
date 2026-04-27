// #include "modernrobotics/SerialPort.hpp"
#include "modernrobotics/robot_arm.hpp"
#include <iostream>
#include <cmath>

Eigen::VectorXd radToDeg(const Eigen::VectorXd ang){
        Eigen::VectorXd result = ang.unaryExpr([](double x) {return x * 180 / M_PI; });
        return result;
}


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

        Eigen::VectorXd  thetas(5);
        thetas << 0.6732, -0.5184, 0.7802, -1.0961, 0.0;
        RobotArm robot{M};

        robot.addRevoluteJoint({0, 0, 1},{0, 0, 0});
        robot.addRevoluteJoint({0, 1, 0},{0.025, 0, 0.35});
        robot.addRevoluteJoint({0, 1, 0},{0.247, 0, 0.35});
        robot.addRevoluteJoint({0, 1, 0},{0.469, 0, 0.35});
        robot.addRevoluteJoint({0, 0, -1},{0.469, 0, 0.35});
        S = robot.FKSpace(thetas);
        // std::cout<<"The Forward Kinematics resulted ...\n"<<S<<std::endl; 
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
        Matrix4d M2R = IDENTITY4;
        // M2R.block<3,3>(0,0) = Eigen::MatrixXd::Identity(3,3);
        M2R(0,3) = 2;
        // M2R.block<1,4>(3,0) = LowerRow;
        double ew = 1, ev = 0.5;
        std::vector<double> Js2R = {0, 0};
        RobotArm robot2R(M2R);
     
        robot2R.addRevoluteJoint({0, 0, 1},{-2, 0, 0});
        robot2R.addRevoluteJoint({0, 0, 1},{-1, 0, 0});
       
        Matrix4d Tsd;
        Tsd << -0.5 ,-0.866, 0.0, 0.366,
                0.866, -0.5 ,0.0 ,1.366,
                0.0, 0.0, 1.0, 0.0,
                0, 0 ,0 ,1;
        std::pair<Eigen::VectorXd, bool> IKResult;

        IKResult = robot2R.IKBody(Tsd,Js2R, ew, ev);
        
        if (IKResult.second){
        
        std::cout<<"The inverse Kinematics is given by ....\n"<<radToDeg(IKResult.first)<<std::endl;
        }else{

        std::cout<<"The inverse Kinematics is was not successful....\n"<<radToDeg(IKResult.first)<<std::endl;


        }
        // Let's confirm 
        Matrix4d S2Rs, S2Rb;               
        Eigen::VectorXd Js(2);
        Js << 0, M_PI/6;

        S2Rb = robot2R.FKBody(IKResult.first);
        // S2Rs = FKSpace(robot2R, Js);
        // std::cout<<"The Space Forward Kinematics resulted ...\n"<<S2Rs<<std::endl; 
        std::cout<<"The Body Forward Kinematics resulted ...\n"<<S2Rb<<std::endl; 

        return 0;
}