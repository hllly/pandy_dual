// 作者: hll（联系: 1757853547@qq.com）
// 功能: 采样式 MPPI 控制器的通用节点基类与动力学接口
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

struct Params {
  double dt{0.01};
  std::vector<double> viscous;      // 粘性摩擦系数（Nm·s/rad）
  std::vector<double> torque_limit; // 扭矩限制（Nm）
  std::vector<double> q_min, q_max; // 关节软限位
  std::vector<double> dq_min, dq_max;
  std::vector<double> u_min, u_max; // 加速度限制
};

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

struct Target {
  std::vector<double> q, qd, qdd;
  bool valid{false};
};

class BaseNode : public rclcpp::Node {
public:
  BaseNode(const std::string& name) : rclcpp::Node(name) {}

protected:
  // 参数与接口缓存
  Params P;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string state_topic{"/joint_states"};
  std::string torque_topic{"torque_cmd"};

  // 动力学模型与状态缓存
  Dyn dyn;
  std::vector<std::string> order;
  std::vector<double> q, dq;
  Target tgt;
  bool have_state{false}, estop{false};

  // 通信句柄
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
    // 主循环：根据状态生成扭矩并执行限幅
    if (!have_state) return;
    std::vector<double> tau = estop ? std::vector<double>(q.size(),0.0) : compute_tau();
    for (size_t i=0;i<tau.size(); ++i){
      double lim = P.torque_limit[i];
      if (tau[i]> lim) tau[i]=lim;
      if (tau[i]<-lim) tau[i]=-lim;
    }
    std_msgs::msg::Float64MultiArray m; m.data = tau; pub_tau->publish(m);
  }

  virtual std::vector<double> compute_tau() = 0;

  // 工具函数
  Eigen::VectorXd EV(const std::vector<double>& v) const { return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()); }
  std::vector<double> SV(const Eigen::VectorXd& v) const { return std::vector<double>(v.data(), v.data()+v.size()); }
};

} // 命名空间 oc 结束


#include <random>
namespace oc {

class MPPINode : public BaseNode {
public:
  MPPINode() : BaseNode("sampling_mppi_controller"){
    // 读取 MPPI 参数（滚动长度、采样数、温度、噪声等）
    N = this->declare_parameter("N", 30);
    K = this->declare_parameter("K", 200);
    lambda = this->declare_parameter("lambda", 1.0);
    sigma = this->declare_parameter("sigma", 0.8);
    seed = this->declare_parameter("seed", 1234);
    wq = this->declare_parameter("q_weight", std::vector<double>{10.0});
    wdq= this->declare_parameter("dq_weight", std::vector<double>{1.0});
    wu = this->declare_parameter("u_weight", std::vector<double>{0.1});
    init_common("Sampling MPC (MPPI)");
    rng.seed(seed);
  }

  std::vector<double> compute_tau() override {
    const int n = q.size();
    Eigen::VectorXd wqv = EV(wq); if (wqv.size()!=n) wqv = Eigen::VectorXd::Constant(n, wqv(0));
    Eigen::VectorXd wdqv= EV(wdq);if (wdqv.size()!=n) wdqv= Eigen::VectorXd::Constant(n, wdqv(0));
    Eigen::VectorXd wuv = EV(wu); if (wuv.size()!=n) wuv = Eigen::VectorXd::Constant(n, wuv(0));

    // 名义控制序列，若尺寸变化则重新初始化
    if ((int)u_nom.size()!=N) u_nom.assign(N, Eigen::VectorXd::Zero(n));

    std::normal_distribution<double> norm(0.0, sigma);
    std::vector<double> S(K, 0.0);
    std::vector<std::vector<Eigen::VectorXd>> eps(K, std::vector<Eigen::VectorXd>(N, Eigen::VectorXd::Zero(n)));

    // 并行生成 K 条采样轨迹
    for (int kidx=0;kidx<K; ++kidx){
      Eigen::VectorXd x(2*n); x << EV(q), EV(dq);
      double J=0.0;
      for (int t=0;t<N; ++t){
        Eigen::VectorXd du(n);
        for (int i=0;i<n; ++i) du(i) = norm(rng);
        eps[kidx][t] = du;
        Eigen::VectorXd u = u_nom[t] + du;
        // 控制限幅，确保满足加速度边界
        for (int i=0;i<n; ++i){
          u(i) = std::min(std::max(u(i), P.u_min[i]), P.u_max[i]);
        }
        // 简化动力学：积分器模型 x+ = A x + B u
        Eigen::VectorXd xnext = x;
        for (int i=0;i<n; ++i){
          xnext(i) += P.dt * x(n+i);
          xnext(n+i) += u(i);
          // 状态限幅，保持在软约束内
          xnext(i) = std::min(std::max(xnext(i), P.q_min[i]), P.q_max[i]);
          xnext(n+i) = std::min(std::max(xnext(n+i), P.dq_min[i]), P.dq_max[i]);
        }
        // 分别积累位置、速度和控制的加权代价
        Eigen::VectorXd xr(2*n); xr << EV(tgt.q), EV(tgt.qd);
        Eigen::VectorXd e = x - xr;
        J += 0.5*(e.head(n).cwiseProduct(wqv).cwiseProduct(e.head(n))).sum();
        J += 0.5*(e.tail(n).cwiseProduct(wdqv).cwiseProduct(e.tail(n))).sum();
        J += 0.5*(wuv.cwiseProduct(u.cwiseProduct(u))).sum();
        x = xnext;
      }
      // 添加末端误差代价
      Eigen::VectorXd xr(2*n); xr << EV(tgt.q), EV(tgt.qd);
      Eigen::VectorXd et = x - xr;
      J += 0.5*(et.squaredNorm());
      S[kidx] = J;
    }

    // 依据温度参数计算 softmin 权重
    double Smin = *std::min_element(S.begin(), S.end());
    std::vector<double> wts(K, 0.0);
    double denom = 0.0;
    for (int kidx=0;kidx<K; ++kidx){
      wts[kidx] = std::exp(-(S[kidx] - Smin)/std::max(1e-9, lambda));
      denom += wts[kidx];
    }
    for (auto& w : wts) w /= std::max(1e-9, denom);

    // 更新名义控制序列
    for (int t=0;t<N; ++t){
      Eigen::VectorXd du = Eigen::VectorXd::Zero(n);
      for (int kidx=0;kidx<K; ++kidx){
        du += wts[kidx] * eps[kidx][t];
      }
      u_nom[t] += du;
      // 限幅确保仍在控制范围
      for (int i=0;i<n; ++i){
        u_nom[t](i) = std::min(std::max(u_nom[t](i), P.u_min[i]), P.u_max[i]);
      }
    }

    // 取第一个控制量用于输出
    Eigen::VectorXd ddq = u_nom[0];
    // 动力学映射成关节力矩，同时考虑粘性摩擦
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute(q, dq, M, C, G);
    Eigen::VectorXd Fv = EV(P.viscous).cwiseProduct(EV(dq));
    Eigen::VectorXd tau = M * ddq + C + G + Fv;
    // 滑动序列，实现滚动优化
    for (int t=0;t<N-1; ++t) u_nom[t] = u_nom[t+1];
    u_nom.back().setZero();
    return SV(tau);
  }

private:
  int N{30}, K{200}, seed{1234};
  double lambda{1.0}, sigma{0.8};
  std::vector<double> wq, wdq, wu;
  std::vector<Eigen::VectorXd> u_nom;
  std::mt19937 rng; // 随机采样器
};

class ControllerNode : public MPPINode {
public: ControllerNode() : MPPINode() {}
};

} // 命名空间 oc 结束
