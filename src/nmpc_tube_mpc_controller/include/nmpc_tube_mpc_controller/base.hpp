// 作者: pj（联系: 1757853547@qq.com）
// 功能: 提供 NMPC Tube-MPC 控制器的公共节点基类与动力学工具
#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <urdf_parser/urdf_parser.h>
#include <Eigen/Dense>
#include <optional>
#include <algorithm>

namespace oc {

// 控制器公共参数：采样周期、摩擦与各种界限
struct Params {
  double dt{0.01};
  std::vector<double> viscous;      // 粘性摩擦系数（Nm·s/rad）
  std::vector<double> torque_limit; // 扭矩上限（Nm）
  std::vector<double> q_min, q_max; // 关节软限位（Tube MPC 使用）
  std::vector<double> dq_min, dq_max;
  std::vector<double> u_min, u_max; // 加速度限制
};

// 基于 KDL 的动力学模型，可计算质量矩阵与重力等项
class Dyn {
public:
  bool init_from_urdf(const std::string& urdf_xml, const std::string& base, const std::string& tip){
    if (urdf_xml.empty()) return false;
    if (!kdl_parser::treeFromString(urdf_xml, tree_)) return false;
    if (!tree_.getChain(base, tip, chain_)) return false;
    dof_ = chain_.getNrOfJoints();
    grav_ = KDL::Vector(0,0,-9.81);
    dyn_ = std::make_unique<KDL::ChainDynParam>(chain_, grav_);
    joint_names_.clear();
    for (unsigned int i=0;i<chain_.getNrOfSegments(); ++i){
      const auto& j = chain_.getSegment(i).getJoint();
      if (j.getType()!=KDL::Joint::None) joint_names_.push_back(j.getName());
    }
    return true;
  }
  size_t dof() const { return dof_; }
  const std::vector<std::string>& joint_names() const { return joint_names_; }
  void compute(const std::vector<double>& q, const std::vector<double>& dq, Eigen::MatrixXd& M, Eigen::VectorXd& C, Eigen::VectorXd& G){
    // 若未成功初始化，则返回单位惯量与零补偿，避免崩溃
    if (!dyn_){
      size_t n = q.size();
      M = Eigen::MatrixXd::Identity(n,n);
      C = Eigen::VectorXd::Zero(n);
      G = Eigen::VectorXd::Zero(n);
      return;
    }
    const size_t n = dof_;
    KDL::JntArray qk(n), dqk(n);
    for (size_t i=0;i<n;++i){ qk(i) = (i<q.size()? q[i]:0.0); dqk(i)=(i<dq.size()? dq[i]:0.0); }
    KDL::JntSpaceInertiaMatrix Mk(n); KDL::JntArray Ck(n), Gk(n);
    dyn_->JntToMass(qk, Mk);
    dyn_->JntToCoriolis(qk, dqk, Ck);
    dyn_->JntToGravity(qk, Gk);
    M = Eigen::MatrixXd::Zero(n,n);
    for (size_t r=0;r<n; ++r) for (size_t c=0;c<n; ++c) M(r,c) = Mk(r,c);
    C = Eigen::VectorXd(n); for (size_t i=0;i<n;++i) C(i) = Ck(i);
    G = Eigen::VectorXd(n); for (size_t i=0;i<n;++i) G(i) = Gk(i);
  }
private:
  KDL::Tree tree_; KDL::Chain chain_;
  std::unique_ptr<KDL::ChainDynParam> dyn_;
  KDL::Vector grav_;
  size_t dof_{0}; std::vector<std::string> joint_names_;
};

// 目标集合，保存最新的关节目标与有效性
struct Target {
  std::vector<double> q, qd, qdd;
  bool valid{false};
};

// Tube-MPC 控制器共用的 ROS2 节点基类
class BaseNode : public rclcpp::Node {
public:
  BaseNode(const std::string& name) : rclcpp::Node(name) {}

protected:
  // 参数与接口缓存
  Params P;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string state_topic{"/joint_states"};
  std::string torque_topic{"torque_cmd"};

  // 动力学及状态缓存
  Dyn dyn;
  std::vector<std::string> order;
  std::vector<double> q, dq;
  Target tgt;
  bool have_state{false}, estop{false};

  // 通信相关句柄
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  void init_common(const std::string& banner){
    this->declare_parameter("robot_description", std::string(""));
    this->declare_parameter("base_link", base_link);
    this->declare_parameter("tip_link", tip_link);
    this->declare_parameter("state_topic", state_topic);
    this->declare_parameter("torque_topic", torque_topic);
    this->declare_parameter("dt", P.dt);
    this->get_parameter("base_link", base_link);
    this->get_parameter("tip_link", tip_link);
    this->get_parameter("state_topic", state_topic);
    this->get_parameter("torque_topic", torque_topic);
    this->get_parameter("dt", P.dt);

    std::string urdf_xml; this->get_parameter("robot_description", urdf_xml);
    if (!dyn.init_from_urdf(urdf_xml, base_link, tip_link)){
      RCLCPP_WARN(get_logger(), "KDL dynamics init failed; using identity M and zero C/G.");
    }
    size_t n = dyn.dof()>0? dyn.dof(): 6;
    order = dyn.joint_names();
    if (order.empty()){ order = std::vector<std::string>(n); for (size_t i=0;i<n;++i) order[i] = "joint"+std::to_string(i+1); }

    auto pad=[&](std::vector<double>& v, double d){
      // pad：若输入为空或长度不足，则扩展为指定长度
      if (v.empty()) v.resize(n, d);
      if (v.size()==1) v=std::vector<double>(n, v[0]);
      if (v.size()!=n) v.resize(n, v.back());
    };
    P.viscous = this->declare_parameter("viscous", std::vector<double>{0.0});
    P.torque_limit = this->declare_parameter("torque_limit", std::vector<double>{50.0});
    P.q_min = this->declare_parameter("q_min", std::vector<double>{-3.14});
    P.q_max = this->declare_parameter("q_max", std::vector<double>{ 3.14});
    P.dq_min = this->declare_parameter("dq_min", std::vector<double>{-2.0});
    P.dq_max = this->declare_parameter("dq_max", std::vector<double>{ 2.0});
    P.u_min = this->declare_parameter("u_min", std::vector<double>{-5.0});
    P.u_max = this->declare_parameter("u_max", std::vector<double>{ 5.0});
    pad(P.viscous, 0.0); pad(P.torque_limit, 50.0);
    pad(P.q_min,-3.14); pad(P.q_max,3.14);
    pad(P.dq_min,-2.0); pad(P.dq_max,2.0);
    pad(P.u_min,-5.0); pad(P.u_max,5.0);

    q.assign(n,0.0); dq.assign(n,0.0);

    pub_tau = this->create_publisher<std_msgs::msg::Float64MultiArray>(torque_topic, 10);
    sub_js = this->create_subscription<sensor_msgs::msg::JointState>(state_topic, 50, std::bind(&BaseNode::on_js, this, std::placeholders::_1));
    sub_traj = this->create_subscription<trajectory_msgs::msg::JointTrajectory>("~joint_target", 10, std::bind(&BaseNode::on_traj, this, std::placeholders::_1));
    srv_estop = this->create_service<std_srvs::srv::Trigger>("~estop", [this](auto, auto res){ estop=true; res->success=true; res->message="estop"; });
    srv_hold  = this->create_service<std_srvs::srv::Trigger>("~hold_current", [this](auto, auto res){ tgt.q=q; tgt.qd=std::vector<double>(q.size(),0.0); tgt.qdd=std::vector<double>(q.size(),0.0); tgt.valid=true; res->success=true; res->message="holding"; });

    timer = this->create_wall_timer(std::chrono::duration<double>(P.dt), std::bind(&BaseNode::loop, this));
    RCLCPP_INFO(get_logger(), "%s ready. dof=%zu dt=%.3f", banner.c_str(), order.size(), P.dt);
  }

  void on_js(const sensor_msgs::msg::JointState::SharedPtr msg){
    for (size_t i=0;i<msg->name.size(); ++i){
      auto it = std::find(order.begin(), order.end(), msg->name[i]);
      if (it==order.end()) continue;
      size_t k = std::distance(order.begin(), it);
      if (i<msg->position.size()) q[k] = msg->position[i];
      if (i<msg->velocity.size()) dq[k] = msg->velocity[i];
    }
    have_state = true;
    if (!tgt.valid){ tgt.q=q; tgt.qd=std::vector<double>(q.size(),0.0); tgt.qdd=std::vector<double>(q.size(),0.0); tgt.valid=true; }
  }

  void on_traj(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg){
    if (msg->points.empty()) return;
    auto last = msg->points.back();
    tgt.q = std::vector<double>(order.size(), 0.0);
    tgt.qd = std::vector<double>(order.size(), 0.0);
    tgt.qdd= std::vector<double>(order.size(), 0.0);
    for (size_t i=0;i<msg->joint_names.size(); ++i){
      auto it = std::find(order.begin(), order.end(), msg->joint_names[i]);
      if (it==order.end()) continue;
      size_t k = std::distance(order.begin(), it);
      if (i<last.positions.size()) tgt.q[k] = last.positions[i];
      if (i<last.velocities.size()) tgt.qd[k] = last.velocities[i];
      if (i<last.accelerations.size()) tgt.qdd[k] = last.accelerations[i];
    }
    tgt.valid = true;
  }

  void loop(){
    // 主循环：若未急停则计算控制力矩并限幅
    if (!have_state) return;
    std::vector<double> tau = estop ? std::vector<double>(q.size(),0.0) : compute_tau();
    for (size_t i=0;i<tau.size(); ++i){
      double lim = P.torque_limit[i];
      if (tau[i]> lim) tau[i]=lim;
      if (tau[i]<-lim) tau[i]=-lim;
    }
    std_msgs::msg::Float64MultiArray m; m.data = tau; pub_tau->publish(m);
  }

  virtual std::vector<double> compute_tau() = 0; // 子类实现的控制律

  // 工具函数
  Eigen::VectorXd EV(const std::vector<double>& v) const { return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()); } // std::vector -> Eigen
  std::vector<double> SV(const Eigen::VectorXd& v) const { return std::vector<double>(v.data(), v.data()+v.size()); }      // Eigen -> std::vector
};

} // 命名空间 oc 结束


namespace oc {

class TubeMPCNode : public BaseNode {
public:
  TubeMPCNode() : BaseNode("nmpc_tube_mpc_controller"){
    // 声明 Tube-MPC 特有参数：预测步长、迭代次数等
    N = this->declare_parameter("N", 25);
    iters = this->declare_parameter("iters", 10);
    step = this->declare_parameter("step", 0.2);
    tube_radius = this->declare_parameter("tube_radius", 0.05);
    wq = this->declare_parameter("q_weight", std::vector<double>{10.0});
    wdq = this->declare_parameter("dq_weight", std::vector<double>{1.0});
    wu = this->declare_parameter("u_weight", std::vector<double>{0.1});
    init_common("NMPC/Tube-MPC");
  }

  std::vector<double> compute_tau() override {
    const int n = q.size();
    Eigen::VectorXd wqv = EV(wq); if (wqv.size()!=n) wqv = Eigen::VectorXd::Constant(n, wqv(0));
    Eigen::VectorXd wdqv= EV(wdq);if (wdqv.size()!=n) wdqv= Eigen::VectorXd::Constant(n, wdqv(0));
    Eigen::VectorXd wuv = EV(wu); if (wuv.size()!=n) wuv = Eigen::VectorXd::Constant(n, wuv(0));

    // 计算局部积分器模型的 LQR 增益，作为管状反馈
    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(2*n,2*n);
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(2*n,n);
    for (int i=0;i<n; ++i){ A(i, n+i) = P.dt; B(n+i, i) = 1.0; }
    Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(2*n,2*n);
    Q.topLeftCorner(n,n) = (10.0*wqv).asDiagonal();
    Q.bottomRightCorner(n,n) = (1.0*wdqv).asDiagonal();
    Eigen::MatrixXd R = (0.1*wuv).asDiagonal();
    Eigen::MatrixXd Pk = Q;
    for(int k=0;k<80; ++k){
      Eigen::MatrixXd S = R + B.transpose()*Pk*B;
      Eigen::MatrixXd K = S.inverse()*B.transpose()*Pk*A;
      Pk = Q + A.transpose()*(Pk - Pk*B*K)*A;
      Ktube = K;
    }

    // 通过梯度下降规划名义轨迹序列，并施加约束收紧
    std::vector<Eigen::VectorXd> x(N+1, Eigen::VectorXd::Zero(2*n));
    std::vector<Eigen::VectorXd> u(N, Eigen::VectorXd::Zero(n));
    x[0] = (Eigen::VectorXd(2*n) << EV(q), EV(dq)).finished();
    Eigen::VectorXd xr(2*n); xr << EV(tgt.q), EV(tgt.qd);

    // 按管状半径收紧状态边界
    Eigen::VectorXd qmin = EV(P.q_min) + Eigen::VectorXd::Constant(n, tube_radius);
    Eigen::VectorXd qmax = EV(P.q_max) - Eigen::VectorXd::Constant(n, tube_radius);
    Eigen::VectorXd dqmin= EV(P.dq_min) + Eigen::VectorXd::Constant(n, tube_radius);
    Eigen::VectorXd dqmax= EV(P.dq_max) - Eigen::VectorXd::Constant(n, tube_radius);

    auto clamp = [&](Eigen::VectorXd& s){
      for (int i=0;i<n; ++i){
        s(i) = std::min(std::max(s(i), qmin(i)), qmax(i));
        s(n+i) = std::min(std::max(s(n+i), dqmin(i)), dqmax(i));
      }
    };

    for (int g=0; g<iters; ++g){
      // 前向模拟状态滚动
      for (int k=0;k<N; ++k){
        x[k+1] = A*x[k] + B*u[k];
        clamp(x[k+1]);
      }
      // 根据伴随量计算控制梯度
      std::vector<Eigen::VectorXd> lam(N+1, Eigen::VectorXd::Zero(2*n));
      lam[N] = Q * (x[N] - xr);
      for (int k=N-1; k>=0; --k){
        Eigen::VectorXd e = x[k] - xr;
        lam[k] = Q*e + A.transpose()*lam[k+1];
        // 阶段代价值的梯度：R u + B^T λ_{k+1}
        Eigen::VectorXd gu = R*u[k] + B.transpose()*lam[k+1];
        u[k] = u[k] - step * gu;
        // 控制限幅
        for (int i=0;i<n; ++i){
          u[k](i) = std::min(std::max(u[k](i), P.u_min[i]), P.u_max[i]);
        }
      }
    }

    // 对偏差施加管状反馈
    Eigen::VectorXd x0(2*n); x0 << EV(q), EV(dq);
    Eigen::VectorXd u0 = u[0] + (-Ktube)*(x0 - x[0]);
    // 动力学映射为扭矩指令
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute(q, dq, M, C, G);
    Eigen::VectorXd Fv = EV(P.viscous).cwiseProduct(EV(dq));
    Eigen::VectorXd tau = M * u0 + C + G + Fv;
    return SV(tau);
  }

private:
  int N{25}, iters{10};
  double step{0.2}, tube_radius{0.05};
  std::vector<double> wq, wdq, wu;
  Eigen::MatrixXd Ktube; // 管状反馈增益
};

class ControllerNode : public TubeMPCNode {
public: ControllerNode() : TubeMPCNode() {}
};

} // 命名空间 oc 结束
