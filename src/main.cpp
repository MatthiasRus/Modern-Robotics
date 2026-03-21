#include "se3.hpp"
#include "so3.hpp"
#include "kinematics.hpp"
#include <iostream>

int main(void){
        Eigen::Matrix4d S = IDENTITY4;
        std::vector<Joint> joints;

        Joint joint1, joint2, joint3, joint4, joint5; 

        joint1.omega << 0, 0, 1;
        joint1.q     << 0, 0, 0.073;
        joint1.type = 'R';

        joint2.omega << 0, 1, 0;
        joint2.q     << 0, 0, 0.095;
        joint2.type = 'R';
      
        joint3.omega << 0, 1, 0;
        joint3.q     << 0, 0, 0.200;
        joint3.type = 'R';
 
        joint4.omega << 0, 1, 0;
        joint4.q     << 0, 0, 0.345;
        joint4.type = 'R';
   
        joint5.omega << 1, 0, 0;
        joint5.q     << 0, 0, 0.410;
        joint5.type = 'R';
     
        joints = {joint1, joint2, joint3, joint4, joint5};
    
       

        Eigen::Matrix4d M;
        Eigen::RowVector4d LowerRow;
        LowerRow<<0,0,0,1;        
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        Eigen::Vector3d P;
        P<<0,0,0.44;
        M.block<3,3>(0,0) = R;
        M.block<3,1>(0,3) = P;
        M.block<1,4>(3,0) = LowerRow;

        std::vector<double>  thetas = {0, 0, 0, 0,0};
     
        S = FK(M,joints, thetas);
        std::cout<<"The Forward Kinematics resulted ...\n"<<S<<std::endl; 
      
        
        Eigen::MatrixXd Jacobian = JacobianSpace(joints,thetas);
        std::cout<<"The Jacobian Matrix resulted ....\n"<<Jacobian<<std::endl;
        return 0;
}