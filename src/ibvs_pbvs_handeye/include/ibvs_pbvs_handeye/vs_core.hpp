// 作者: hll（联系: 1757853547@qq.com）
// 功能: 图像/姿态视觉伺服核心算法定义
#pragma once
#include <vector>
#include <string>
#include <unordered_map>
#include <Eigen/Dense>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl_parser/kdl_parser.hpp>

namespace vs {

//SE3 辅助工具
struct Pose {
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  static Pose Identity(){ return Pose{Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero()}; }
  Eigen::Matrix4d matrix() const { Eigen::Matrix4d T=Eigen::Matrix4d::Identity(); T.topLeftCorner<3,3>()=R; T.topRightCorner<3,1>()=t; return T; }
  Pose inverse() const {
    Pose X; X.R = R.transpose(); X.t = -X.R * t; return X;
  }
  Pose operator*(const Pose& other) const {
    Pose X; X.R = R * other.R; X.t = R * other.t + t; return X;
  }
};

inline Eigen::Matrix<double,6,6> adjoint(const Pose& T){
  Eigen::Matrix<double,6,6> Ad = Eigen::Matrix<double,6,6>::Zero();
  Ad.topLeftCorner<3,3>() = T.R;
  Ad.bottomRightCorner<3,3>() = T.R;
  Eigen::Matrix3d tx;
  tx << 0,-T.t.z(),T.t.y(),
        T.t.z(),0,-T.t.x(),
        -T.t.y(),T.t.x(),0;
  Ad.topRightCorner<3,3>() = Eigen::Matrix3d::Zero();
  Ad.bottomLeftCorner<3,3>() = tx * T.R;
  return Ad;
}

struct CameraIntrinsics {
  double fx{0}, fy{0}, cx{0}, cy{0};
};

//KDL 包装类
class KDLModel {
public:
  bool init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip);
  size_t dof() const { return dof_; }
  std::vector<std::string> joint_names() const { return joint_names_; }
  Eigen::MatrixXd jacobian(const std::vector<double>& q);
private:
  KDL::Tree tree_;
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainJntToJacSolver> jac_;
  size_t dof_{0};
  std::vector<std::string> joint_names_;
};

// 视觉伺服核心计算
class VisualServo {
public:
  //IBVS 模式：输入归一化图像点与期望点及各自深度
  // 返回相机速度向量（线速度与角速度六维）
  static Eigen::Matrix<double,6,1> ibvs_step(const std::vector<Eigen::Vector2d>& pts,
                                             const std::vector<Eigen::Vector2d>& pts_star,
                                             const std::vector<double>& depths,
                                             double lambda=0.8, double mu=1e-4);

  //PBVS 模式：输入当前与期望的位姿 T_c_o、T_c*_o
  static Eigen::Matrix<double,6,1> pbvs_step(const Pose& T_c_o, const Pose& T_cstar_o,
                                             double lambda_t=0.8, double lambda_r=0.8);
};

// 工具函数
// 返回按列展开的伪逆（若需要矩阵形式可重新映射）
Eigen::VectorXd damped_pinv(const Eigen::MatrixXd& J, double lambda=1e-4);

} // 命名空间 vs 结束
