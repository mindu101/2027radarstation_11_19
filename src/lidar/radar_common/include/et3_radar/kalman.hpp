#pragma once
#include <Eigen/Dense>
namespace et3 {
// 地面目标使用恒速状态 [x,y,vx,vy]。Z 仅保留观测框中心，不虚构垂直运动速度。
// R 的单位为 m²，Q 由加速度标准差(m/s²)及实际时间间隔生成。
struct Kalman {
  Eigen::Vector4d x=Eigen::Vector4d::Zero();
  Eigen::Matrix4d p=Eigen::Matrix4d::Identity();
  void predict(double dt,double acceleration_std) {
    if(dt<=0)return;
    Eigen::Matrix4d f=Eigen::Matrix4d::Identity();f(0,2)=dt;f(1,3)=dt;
    Eigen::Matrix<double,4,2> g;g<<dt*dt/2,0,0,dt*dt/2,dt,0,0,dt;
    x=f*x;p=f*p*f.transpose()+g*g.transpose()*acceleration_std*acceleration_std;
    p=(p+p.transpose()).eval()*0.5;
  }
  double distance2(const Eigen::Vector2d& z,double variance) const {
    Eigen::Matrix2d s=p.topLeftCorner<2,2>()+Eigen::Matrix2d::Identity()*variance;
    Eigen::Vector2d r=z-x.head<2>();return r.dot(s.ldlt().solve(r));
  }
  void update(const Eigen::Vector2d& z,double variance) {
    Eigen::Matrix<double,2,4> h=Eigen::Matrix<double,2,4>::Zero();h(0,0)=1;h(1,1)=1;
    Eigen::Matrix2d r=Eigen::Matrix2d::Identity()*variance,s=h*p*h.transpose()+r;
    Eigen::Matrix<double,4,2> k=s.ldlt().solve((p*h.transpose()).transpose()).transpose();
    x+=k*(z-h*x);
    // Joseph 形式比 P=(I-KH)P 更能维持浮点运算下的对称性和半正定性。
    Eigen::Matrix4d a=Eigen::Matrix4d::Identity()-k*h;p=a*p*a.transpose()+k*r*k.transpose();
    p=(p+p.transpose()).eval()*0.5;
  }
};
}
