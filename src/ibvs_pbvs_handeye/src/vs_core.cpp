// 作者: hll（联系: 1757853547@qq.com）
// 功能: 视觉伺服核心函数实现
#include "ibvs_pbvs_handeye/vs_core.hpp"
#include <urdf_parser/urdf_parser.h>

namespace vs {

bool KDLModel::init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip){
  if (urdf_xml.empty()) return false;
  if (!kdl_parser::treeFromString(urdf_xml, tree_)) return false;
  if (!tree_.getChain(base, tip, chain_)) return false;
  jac_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
  dof_ = chain_.getNrOfJoints();
  joint_names_.clear();
  for (unsigned int i=0;i<chain_.getNrOfSegments();++i){
    const auto& j = chain_.getSegment(i).getJoint();
    if (j.getType()!=KDL::Joint::None) joint_names_.push_back(j.getName());
  }
  return true;
}

Eigen::MatrixXd KDLModel::jacobian(const std::vector<double>& q){
  KDL::JntArray qk(dof_);
  for (size_t i=0;i<dof_;++i) qk(i) = (i<q.size()? q[i] : 0.0);
  KDL::Jacobian Jk(dof_); jac_->JntToJac(qk, Jk);
  Eigen::MatrixXd J(6,dof_);
  for (size_t c=0;c<dof_;++c) for (int r=0;r<6;++r) J(r,c) = Jk(r,c);
  return J;
}

Eigen::Matrix<double,6,1> VisualServo::ibvs_step(const std::vector<Eigen::Vector2d>& pts,
                                                 const std::vector<Eigen::Vector2d>& pts_star,
                                                 const std::vector<double>& depths,
                                                 double lambda, double mu){
  const size_t n = std::min(std::min(pts.size(), pts_star.size()), depths.size());
  Eigen::VectorXd e(2*n);
  Eigen::MatrixXd L(2*n, 6); L.setZero();
  for (size_t i=0;i<n;++i){
    const double x=pts[i](0), y=pts[i](1);
    const double z = std::max(1e-3, depths[i]);
    const double xs=pts_star[i](0), ys=pts_star[i](1);
    e(2*i+0) = x - xs;
    e(2*i+1) = y - ys;
    // 单个特征点的交互矩阵（归一化图像坐标）
    //[ -1/z, 0, x/z,  x*y, -(1+x^2), y ]
    //[ 0, -1/z, y/z,  1+y^2, -x*y,  -x ]
    L(2*i+0,0) = -1.0/z;
    L(2*i+0,1) = 0;
    L(2*i+0,2) = x/z;
    L(2*i+0,3) = x*y;
    L(2*i+0,4) = -(1 + x*x);
    L(2*i+0,5) = y;
    L(2*i+1,0) = 0;
    L(2*i+1,1) = -1.0/z;
    L(2*i+1,2) = y/z;
    L(2*i+1,3) = 1 + y*y;
    L(2*i+1,4) = -x*y;
    L(2*i+1,5) = -x;
  }
  Eigen::MatrixXd H = L.transpose()*L + mu * Eigen::Matrix<double,6,6>::Identity();
  Eigen::Matrix<double,6,1> v = -lambda * H.ldlt().solve(L.transpose()*e);
  return v;
}

Eigen::Matrix<double,6,1> VisualServo::pbvs_step(const Pose& T_c_o, const Pose& T_cstar_o,
                                                 double lambda_t, double lambda_r){
  // 误差变换：T_e = T_c*^{-1} · T_c
  Pose T_e = T_cstar_o.inverse() * T_c_o;
  // 在期望相机坐标系下的平移误差
  Eigen::Vector3d t_e = T_e.t;
  // 以角轴形式表示的旋转误差
  double cos_theta = (T_e.R.trace() - 1.0) * 0.5;
  cos_theta = std::min(1.0, std::max(-1.0, cos_theta));
  double theta = std::acos(cos_theta);
  Eigen::Vector3d w_e(0,0,0);
  if (theta > 1e-6){
    Eigen::Vector3d axis;
    axis << T_e.R(2,1) - T_e.R(1,2),
            T_e.R(0,2) - T_e.R(2,0),
            T_e.R(1,0) - T_e.R(0,1);
    axis *= 1.0/(2.0*std::sin(theta));
    w_e = theta * axis;
  }
  Eigen::Matrix<double,6,1> v;
  v << -lambda_t * t_e, -lambda_r * w_e;
  return v;
}

Eigen::VectorXd damped_pinv(const Eigen::MatrixXd& J, double lambda){
  // 右伪逆展开为向量形式（若调用，可按列重建矩阵）
  Eigen::MatrixXd JJt = J * J.transpose();
  Eigen::MatrixXd pinv = J.transpose() * (JJt + lambda*lambda*Eigen::MatrixXd::Identity(JJt.rows(), JJt.cols())).inverse();
  Eigen::VectorXd flat(pinv.size());
  Eigen::Map<Eigen::MatrixXd>(flat.data(), pinv.rows(), pinv.cols()) = pinv;
  return flat;
}

} // 命名空间 vs 结束
