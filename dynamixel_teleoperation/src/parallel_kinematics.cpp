
#include "parallel_kinematics.h"
#include<math.h>
using namespace Eigen;
using namespace std;
#define pi 3.1415926

MatrixXd Jac_Velocity_calculation(MatrixXd T)
{
  double r1=35*0.001; //底座平台固定点半径
  double r2=30.5*0.001; //动平台固定点半径

  Vector3d a1(                 0,                 r1, 0);
  Vector3d a2(-r1*cos(30.0/180.0*pi), -r1*sin(30.0/180.0*pi), 0);
  Vector3d a3( r1*cos(30.0/180.0*pi), -r1*sin(30.0/180.0*pi), 0);

  Vector3d b1(                 0,                 r2, 0);
  Vector3d b2(-r2*cos(30.0/180.0*pi), -r2*sin(30.0/180.0*pi), 0);
  Vector3d b3( r2*cos(30.0/180.0*pi), -r2*sin(30.0/180.0*pi), 0);


  Vector3d b01=T.block(0,0,3,3)*b1;
  Vector3d b02=T.block(0,0,3,3)*b2;
  Vector3d b03=T.block(0,0,3,3)*b3;

  Vector3d oo1 = T.block(0,3,3,1);

  Vector3d e1=b01-a1+oo1;
  Vector3d e2=b02-a2+oo1;
  Vector3d e3=b03-a3+oo1;

  e1=e1/e1.norm();
  e2=e2/e2.norm();
  e3=e3/e3.norm();

  MatrixXd JeP(3,6),JeB(3,6);
  JeP.block(0,0,1,3) =  e1.transpose();
  JeP.block(0,3,1,3) = -e1.transpose().cross(b01);
  JeP.block(1,0,1,3) =  e2.transpose();
  JeP.block(1,3,1,3) = -e2.transpose().cross(b02);
  JeP.block(2,0,1,3) =  e3.transpose();
  JeP.block(2,3,1,3) = -e3.transpose().cross(b03);

  JeB.block(0,0,1,3) =  e1.transpose();
  JeB.block(0,3,1,3) = -e1.transpose().cross(a1);
  JeB.block(1,0,1,3) =  e2.transpose();
  JeB.block(1,3,1,3) = -e2.transpose().cross(a2);
  JeB.block(2,0,1,3) =  e3.transpose();
  JeB.block(2,3,1,3) = -e3.transpose().cross(a3);

  return JeP;
}

MatrixXd Jac_Velocity(MatrixXd JeP, MatrixXd J_base, MatrixXd base_pose)
{

  MatrixXd JJT=JeP.transpose()*JeP;
  MatrixXd JJT_damped=JJT;
  typedef JacobiSVD<MatrixXd> XF_SVD;
  XF_SVD svd(JeP, ComputeThinU | ComputeThinV);
  VectorXd singularValues = svd.singularValues();
  cout<<"singularValues:"<<singularValues<<endl;
  double sigma = singularValues(2);
  double landa_max=0.10;
  double sita = 0.10;

  if (sigma < sita)
  {
      double landa = (1-(sigma/sita)*(sigma/sita))*landa_max*landa_max;
      JJT_damped = (JJT+landa*MatrixXd::Identity(6,6));
      cout<<"JJT_damped"<<JJT_damped<<endl;

  }
  MatrixXd Jmp_damped = JJT_damped.inverse()*JeP.transpose();
  MatrixXd JeP_Macro(6,3);
  JeP_Macro.block(0,0,3,3) = base_pose.block(0,0,3,3)*Jmp_damped.block(0,0,3,3);
  JeP_Macro.block(3,0,3,3) = base_pose.block(0,0,3,3)*Jmp_damped.block(3,0,3,3);
  MatrixXd J_Robot(6,5);
  cout<<"test3:"<<endl;
  J_Robot.block(0,0,6,2) = J_base;
  J_Robot.block(0,2,6,3) = JeP_Macro;

  MatrixXd JJT1=J_Robot.transpose()*J_Robot;
  MatrixXd J_Robot1 = JJT1.inverse()*J_Robot.transpose();

  return J_Robot1;
}

Matrix4d parallel_pose_calculate(MatrixXd M1, MatrixXd M2)
{
  Matrix4d M12end = MatrixXd::Identity(4, 4);//marker1 to end
  Matrix4d M22base = MatrixXd::Identity(4, 4);// marker2 to base
  M12end.block<3,1>(0,3) << 0, 20*0.001, 22*0.001;
  M22base.block<3,1>(0,3) <<0, 71*0.001, 43.5*0.001;

  AngleAxisd roll(AngleAxisd(pi/2,Vector3d::UnitX()));
  AngleAxisd pitch(AngleAxisd(0,Vector3d::UnitY()));
  AngleAxisd yaw(AngleAxisd(-120.0/180.0*pi,Vector3d::UnitZ()));
  Matrix3d R2R=roll.matrix() *pitch.matrix() * yaw.matrix();
  Matrix4d M2R = MatrixXd::Identity(4, 4); //the frame of marker to that of robot
  M2R.block<3,3>(0,0) = R2R;
  M12end = M12end*M2R;
  M22base = M22base*M2R;

  Matrix4d parellel_pose = M22base.inverse()*M2.inverse()*M1*M12end;
  return parellel_pose;
}

Matrix4d parallel_pose_calculate_from_target(MatrixXd target_pose, MatrixXd base_pose,MatrixXd parallel_pose)
{

  AngleAxisd roll(AngleAxisd(0,Vector3d::UnitX()));
  AngleAxisd pitch(AngleAxisd(-pi/2,Vector3d::UnitY()));
  AngleAxisd yaw(AngleAxisd(-pi/2,Vector3d::UnitZ()));
  Matrix3d Base2MRIR=roll.matrix() *pitch.matrix() * yaw.matrix();
  Matrix4d Base2MRI = MatrixXd::Identity(4, 4);
  Base2MRI.block<3,1>(0,3) << -92*0.001, 50*0.001, -67*0.001;
  Base2MRI.block(0,0,3,3) = Base2MRIR;

  target_pose = Base2MRI*target_pose;
  Matrix4d end2needle = MatrixXd::Identity(4, 4);//marker1 to end
  end2needle.block<3,1>(0,3) << 1.67*0.001, -12.89*0.001, -275*0.001;

  Matrix4d need_pose = base_pose*parallel_pose*end2needle;
//  Vector3d V_zdeg=need_pose.block(0,3,3,1)-target_pose.block(0,3,3,1);
//  V_zdeg=V_zdeg/V_zdeg.norm();
//  Vector3d V_zcur = need_pose.block(0,2,3,1);

//  Vector3d Vec_Per=V_zcur.cross(V_zdeg);
//  Vec_Per=Vec_Per/Vec_Per.norm();

//  double angle_vector = acos(V_zdeg.dot(V_zcur));
//  cout<<"angle_vector"<<angle_vector<<endl;
//  Matrix3d Rssm;
//  Rssm <<          0, -Vec_Per(2),  Vec_Per(1),
//          Vec_Per(2),           0, -Vec_Per(0),
//         -Vec_Per(1),  Vec_Per(0),           0;

//  Matrix3d Rt=MatrixXd::Identity(3, 3)+sin(angle_vector)*Rssm+(1-cos(angle_vector))*Rssm*Rssm;
//  Matrix4d Relative_Tran = MatrixXd::Identity(4,4);
//  Relative_Tran.block(0,0,3,3) = Rt;

//  Matrix4d new_target_pose = need_pose*Relative_Tran;
//  Matrix4d parallel_pose_target = base_pose.inverse()*new_target_pose*end2needle.inverse();
  Matrix4d parallel_pose_target = base_pose.inverse()*target_pose*end2needle.inverse();
  return parallel_pose_target;
}

Vector3d parallel_inverse(MatrixXd T)
{

  double r1=35*0.001; //底座平台固定点半径
  double r2=30.5*0.001; //动平台固定点半径

  Vector3d a1(                 0,                 r1, 0);
  Vector3d a2(-r1*cos(30.0/180.0*pi), -r1*sin(30.0/180.0*pi), 0);
  Vector3d a3( r1*cos(30.0/180.0*pi), -r1*sin(30.0/180.0*pi), 0);

  Vector4d b1(                 0,                 r2, 0,  1);
  Vector4d b2(-r2*cos(30.0/180.0*pi), -r2*sin(30.0/180.0*pi), 0,  1);
  Vector4d b3( r2*cos(30.0/180.0*pi), -r2*sin(30.0/180.0*pi), 0,  1);

  Vector4d b01=T*b1;
  Vector4d b02=T*b2;
  Vector4d b03=T*b3;

  Vector3d L1_V = b01.head(3)-a1;
  Vector3d L2_V = b02.head(3)-a2;
  Vector3d L3_V = b03.head(3)-a3;

  Vector3d L;
  L[0] = L1_V.norm();
  L[1] = L2_V.norm();
  L[2] = L3_V.norm();
  return L;
}
Matrix4d needle_pose_calculate(MatrixXd M1)
{
  Matrix4d M12end = MatrixXd::Identity(4, 4);//marker1 to end
  M12end.block<3,1>(0,3) << 0, 20*0.001, 22*0.001;

  AngleAxisd roll(AngleAxisd(pi/2,Vector3d::UnitX()));
  AngleAxisd pitch(AngleAxisd(0,Vector3d::UnitY()));
  AngleAxisd yaw(AngleAxisd(-120.0/180.0*pi,Vector3d::UnitZ()));
  Matrix3d R2R=roll.matrix() *pitch.matrix() * yaw.matrix();
  Matrix4d M2R = MatrixXd::Identity(4, 4); //the frame of marker to that of robot
  M2R.block<3,3>(0,0) = R2R;
  M12end = M12end*M2R;

  Matrix4d end2needle = MatrixXd::Identity(4, 4);//marker1 to end
  end2needle.block<3,1>(0,3) << 1.67*0.001, -12.89*0.001, -266*0.001;

  Matrix4d needle_pose = M1*M12end*end2needle;
  return needle_pose;
}

Matrix4d base_pose_calculate(MatrixXd M2) //Base frame of robot to base frame of parallel
{

  Matrix4d M22base = MatrixXd::Identity(4, 4);// marker2 to base
  M22base.block<3,1>(0,3) <<0, 71*0.001, 43.5*0.001;

  AngleAxisd roll(AngleAxisd(pi/2,Vector3d::UnitX()));
  AngleAxisd pitch(AngleAxisd(0,Vector3d::UnitY()));
  AngleAxisd yaw(AngleAxisd(-120.0/180.0*pi,Vector3d::UnitZ()));
  Matrix3d R2R=roll.matrix() *pitch.matrix() * yaw.matrix();
  Matrix4d M2R = MatrixXd::Identity(4, 4); //the frame of marker to that of robot
  M2R.block<3,3>(0,0) = R2R;

  M22base = M22base*M2R;

  Matrix4d base_pose = M2*M22base;
  return base_pose;
}
Matrix4d base_pose_calculate_from_targer(MatrixXd target, MatrixXd parallel_pose)//Base frame of robot to base frame of parallel
{

  Matrix4d target2entrance = MatrixXd::Identity(4, 4);
  target2entrance.block<3,1>(0,3) << 0, 0, 0*0.001;


  AngleAxisd roll(AngleAxisd(0,Vector3d::UnitX()));
  AngleAxisd pitch(AngleAxisd(-pi/2,Vector3d::UnitY()));
  AngleAxisd yaw(AngleAxisd(-pi/2,Vector3d::UnitZ()));
  Matrix3d Base2MRIR=roll.matrix() *pitch.matrix() * yaw.matrix();
  Matrix4d Base2MRI = MatrixXd::Identity(4, 4);
  Base2MRI.block<3,1>(0,3) << -92*0.001, 50*0.001, -67*0.001;
  Base2MRI.block(0,0,3,3) = Base2MRIR;

  target = Base2MRI*target*target2entrance;

  Matrix4d end2needle = MatrixXd::Identity(4, 4);//marker1 to end
  end2needle.block<3,1>(0,3) << 1.67*0.001, -12.89*0.001, -275*0.001;

  Matrix4d base_pose = target*end2needle.inverse()*parallel_pose.inverse();
  return base_pose;
}

Matrix4d calibration_base2cam(MatrixXd M3)
{

  Matrix4d Base2M3 = MatrixXd::Identity(4, 4);// marker2 to base
  Base2M3.block<3,1>(0,3) <<-0.208, -0.1298, 0.2072;

  AngleAxisd roll(AngleAxisd(0,Vector3d::UnitX()));
  AngleAxisd pitch(AngleAxisd(-pi/2,Vector3d::UnitY()));
  AngleAxisd yaw(AngleAxisd(pi/2,Vector3d::UnitZ()));
  Matrix3d B2M3R=roll.matrix() *pitch.matrix() * yaw.matrix();
  Matrix4d B2M3RT = MatrixXd::Identity(4, 4); //the frame of marker to that of robot
  B2M3RT.block<3,3>(0,0) = B2M3R;
  Base2M3 = Base2M3*B2M3RT;

  Matrix4d B2Cam = Base2M3*M3.inverse();
  return B2Cam;
}

Vector3d transR2RPY(Matrix3d t,string xyz)
{
    Vector3d rpy;
    // t   x    y   z
    //     0    1   2   3
    //0   nx   ox  ax   0
    //1   ny   oy  ay   0
    //2   nz   oz  az   0
    //3    0    0   0   1

    if(xyz == "xyz")
    {
        if( fabs(t(2,2)) < 1e-12 && fabs(t(1,2)) < 1e-12 )
        {//% singularity
            rpy(0) = 0;  //% roll is zero
            rpy(1) = atan2(t(0,2), t(2,2));  //% pitch
            rpy(2) = atan2(t(1,0), t(1,1));  //% yaw is sum of roll+yaw
        }
        else
        {
            rpy(0) = atan2(-t(1,2), t(2,2));        //% roll
            //% compute sin/cos of roll angle
            double sr = sin(rpy(0));
            double cr = cos(rpy(0));
            rpy(1) = atan2(t(0,2), cr * t(2,2) - sr * t(1,2));  //% pitch
            rpy(2) = atan2(-t(0,1), t(0,0));        //% yaw
        }
    }
    else if(xyz == "zyx")
    {
        //            % old ZYX order (as per Paul book)
        if( fabs(t(0,0)) < 1e-12 && fabs(t(1,0)) < 1e-12)
        {    //% singularity
            rpy(0) = 0;     // roll is zero
            rpy(1) = atan2(-t(2,0), t(0,0));  // pitch
            rpy(2) = atan2(-t(1,2), t(1,1));  // yaw is difference yaw-roll
        }
        else
        {
            rpy(0) = atan2(t(1,0), t(0,0));
            double sp = sin(rpy(0));
            double cp = cos(rpy(0));
            rpy(1) = atan2(-t(2,0), cp * t(0,0) + sp * t(1,0));
            rpy(2) = atan2(sp * t(0,2) - cp * t(1,2), cp*t(1,1) - sp*t(0,1));
        }
    }

    return rpy;
}

//macro motion

MatrixXd Jac_Velocity_Calculation_Macro(double theta1, double theta2, VectorXd er)
{
  double r = 100*0.001; //radius
  double h = 40*0.001;
  double h1 = 57.8*0.001;
  double theta3 = -30*pi/180.0;

  MatrixXd J(6,2);
  J(0,0)=cos(theta1)*(h + r) + h1*cos(theta1)*cos(theta2) + r*cos(theta1)*(cos(theta2) - 1);
  J(0,1)=-h1*sin(theta1)*sin(theta2) - r*sin(theta1)*sin(theta2);
  J(1,0)=0;
  J(1,1)=-h1*cos(theta2) - r*cos(theta2);
  J(2,0)=-sin(theta1)*(h + r) - h1*cos(theta2)*sin(theta1) - r*sin(theta1)*(cos(theta2) - 1);
  J(2,1)=-h1*cos(theta1)*sin(theta2) - r*cos(theta1)*sin(theta2);

  J(3,0)=(pow(cos(theta1),2)*pow(cos(theta2),2)*((cos(theta1)*sin(theta3) - cos(theta3)*sin(theta1)*sin(theta2))/(cos(theta1)*cos(theta2)) + (sin(theta1)*(sin(theta1)*sin(theta3)
         + cos(theta1)*cos(theta3)*sin(theta2)))/(pow(cos(theta1),2)*cos(theta2))))/(pow(cos(theta1),2)*pow(cos(theta2),2) + pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2));

  J(3,1)=(pow(cos(theta1),2)*pow(cos(theta2),2)*(cos(theta3) + (sin(theta2)*(sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)))/(cos(theta1)*pow(cos(theta2),2))))/
         (pow(cos(theta1),2)*pow(cos(theta2),2) + pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2));

  J(4,0)=((pow(cos(theta1),2)*pow(cos(theta2),2) + pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2))*((cos(theta1)*cos(theta3) + sin(theta1)*sin(theta2)*sin(theta3))
         /pow((pow(cos(theta1),2)*pow(cos(theta2),2) + pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2)),0.5) - ((2*(sin(theta1)*sin(theta3) +
         cos(theta1)*cos(theta3)*sin(theta2))*(cos(theta1)*sin(theta3) - cos(theta3)*sin(theta1)*sin(theta2)) - 2*cos(theta1)*pow(cos(theta2),2)*sin(theta1))*(cos(theta3)*sin(theta1) -
        cos(theta1)*sin(theta2)*sin(theta3)))/(2*pow((pow(cos(theta1),2)*pow(cos(theta2),2) + pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2)),1.5))))/(pow(cos(theta1),2)*pow(cos(theta2),2)
        + pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2) + pow((cos(theta3)*sin(theta1) - cos(theta1)*sin(theta2)*sin(theta3)),2));

  J(4,1)=((pow(cos(theta1),2)*pow(cos(theta2),2) + pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2))*(((2*pow(cos(theta1),2)*cos(theta2)*sin(theta2) -
         2*cos(theta1)*cos(theta2)*cos(theta3)*(sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)))*(cos(theta3)*sin(theta1) - cos(theta1)*sin(theta2)*sin(theta3)))/
         (2*pow((pow(cos(theta1),2)*pow(cos(theta2),2) + pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2)),1.50)) - (cos(theta1)*cos(theta2)*sin(theta3))/
         pow((pow(cos(theta1),2)*pow(cos(theta2),2) + pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2)),0.5)))/(pow(cos(theta1),2)*pow(cos(theta2),2) +
         pow((sin(theta1)*sin(theta3) + cos(theta1)*cos(theta3)*sin(theta2)),2) + pow((cos(theta3)*sin(theta1) - cos(theta1)*sin(theta2)*sin(theta3)),2));

  J(5,0)=(cos(theta2)*sin(theta3)*(cos(theta3)*sin(theta1) - cos(theta1)*sin(theta2)*sin(theta3)))/(pow(cos(theta2),2)*pow(sin(theta3),2) + pow((cos(theta1)*cos(theta3) + sin(theta1)*sin(theta2)*sin(theta3)),2));

  J(5,1)=-(((sin(theta2)*sin(theta3))/(cos(theta1)*cos(theta3) + sin(theta1)*sin(theta2)*sin(theta3)) + (pow(cos(theta2),2)*sin(theta1)*pow(sin(theta3),2))/pow((cos(theta1)*cos(theta3) + sin(theta1)*sin(theta2)*sin(theta3)),2))*
          pow((cos(theta1)*cos(theta3) + sin(theta1)*sin(theta2)*sin(theta3)),2))/(pow(cos(theta2),2)*pow(sin(theta3),2) + pow((cos(theta1)*cos(theta3) + sin(theta1)*sin(theta2)*sin(theta3)),2));

  return J;
}

