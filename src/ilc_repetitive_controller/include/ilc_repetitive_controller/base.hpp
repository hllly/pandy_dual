// 作者: hll（联系: 1757853547@qq.com）
// 功能: ILC 与重复控制通用节点实现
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

namespace ctrl {

struct Params {
  double dt{0.005};
  std::vector<double> viscous;      // 粘性摩擦 Nm·s/rad
  std::vector<double> torque_limit; // 扭矩限制 Nm
};

//KDL 动力学封装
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
    C = Eigen::VectorXd(n); for (size_t i=0;i<n; ++i) C(i) = Ck(i);
    G = Eigen::VectorXd(n); for (size_t i=0;i<n; ++i) G(i) = Gk(i);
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
  Params P;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string state_topic{"/joint_states"};
  std::string torque_topic{"torque_cmd"};

  Dyn dyn;
  std::vector<std::string> order;
  std::vector<double> q, dq;
  Target tgt;
  bool have_state{false}, estop{false};

  // 通信接口
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  void init_common(const std::string& banner){
    // 读取参数并初始化动力学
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
    if (order.empty()){ order = std::vector<std::string>(n); for (size_t i=0;i<n; ++i) order[i] = "joint"+std::to_string(i+1); }

    auto pad=[&](std::vector<double>& v, double d){ if (v.empty()) v.resize(n, d); if (v.size()==1) v=std::vector<double>(n, v[0]); if (v.size()!=n) v.resize(n, v.back()); };
    P.viscous = this->declare_parameter("viscous", std::vector<double>{0.0});
    P.torque_limit = this->declare_parameter("torque_limit", std::vector<double>{50.0});
    pad(P.viscous, 0.0); pad(P.torque_limit, 50.0);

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
    // 缓存关节状态，首次采样时同步目标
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
    // 设置重复学习的参考轨迹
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
    // 定时执行控制器并发布扭矩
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

} // 命名空间 ctrl 结束


#include <fstream>
namespace ctrl {

class ILCNode : public BaseNode {
public:
  ILCNode() : BaseNode("ilc_repetitive_controller"){
    //PD 基础控制
    kp = this->declare_parameter("kp", std::vector<double>{60.0});
    kd = this->declare_parameter("kd", std::vector<double>{12.0});
    //ILC 参数
    T_cycle = this->declare_parameter("cycle_time", 5.0); // 单位: 秒
    N = this->declare_parameter("N_samples", 1000);
    alpha = this->declare_parameter("learning_gain", 0.3);
    save_csv = this->declare_parameter("save_csv", false);
    csv_path = this->declare_parameter("csv_path", std::string("/tmp/ilc_ff.csv"));
    init_common("Iterative Learning Control (ILC)");
    // 参数长度补齐
    auto pad=[&](std::vector<double>& v,double d){ if(v.size()==1) v=std::vector<double>(order.size(),v[0]); if(v.size()!=order.size()) v.resize(order.size(),d); };
    pad(kp,60.0); pad(kd,12.0);
    // 初始化缓冲区
    dt = P.dt;
    idx = 0; running = false; iter = 0;
    ff.assign(N, std::vector<double>(order.size(), 0.0));
    err_prev.assign(N, std::vector<double>(order.size(), 0.0));
    // 创建启停周期的服务
    srv_start = this->create_service<std_srvs::srv::Trigger>("~start_cycle",
      [this](auto, auto res){ start(); res->success=true; res->message="cycle started"; });
    srv_stop = this->create_service<std_srvs::srv::Trigger>("~stop_cycle",
      [this](auto, auto res){ stop(); res->success=true; res->message="cycle stopped"; });
    timer->cancel(); // 重新设置定时器以同步自定义步长
    timer = this->create_wall_timer(std::chrono::duration<double>(dt), std::bind(&ILCNode::step, this));
    RCLCPP_INFO(this->get_logger(), "ILC ready: T=%.2f s, N=%d, dt=%.4f", T_cycle, N, dt);
  }

  void start(){
    idx = 0; running = true; t0 = now();
  }
  void stop(){
    running = false;
    // 更新前馈：ff_{k+1} = ff_k + alpha * e_k
    for (int k=0;k<N; ++k){
      for (size_t j=0;j<order.size(); ++j){
        ff[k][j] += alpha * err_prev[k][j];
      }
    }
    ++iter;
    if (save_csv){
      std::ofstream f(csv_path);
      for (int k=0;k<N; ++k){
        for (size_t j=0;j<order.size(); ++j){
          f << ff[k][j] << (j+1<order.size()? ",":"");
        }
        f << "\n";
      }
      f.close();
      RCLCPP_INFO(this->get_logger(), "Saved ILC feedforward to %s", csv_path.c_str());
    }
  }

  void step(){
    if (!have_state) return;
    if (!running) return;
    // 更新采样索引
    idx++;
    if (idx>=N){ stop(); return; }
    // 计算 PD 基础控制量
    Eigen::VectorXd e = EV(tgt.q) - EV(q);
    Eigen::VectorXd ed = EV(tgt.qd) - EV(dq);
    Eigen::VectorXd v = EV(tgt.qdd) + EV(kd).cwiseProduct(ed) + EV(kp).cwiseProduct(e);
    // 动力学补偿
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute(q, dq, M, C, G);
    Eigen::VectorXd Fv = EV(P.viscous).cwiseProduct(EV(dq));
    Eigen::VectorXd tau = M * v + C + G + Fv;
    // 叠加 ILC 前馈扭矩
    for (size_t j=0;j<order.size(); ++j){
      tau(j) += ff[idx][j];
    }
    // 发布扭矩指令
    std_msgs::msg::Float64MultiArray m; m.data = SV(tau); pub_tau->publish(m);
    // 记录误差供学习使用
    for (size_t j=0;j<order.size(); ++j){
      err_prev[idx][j] = (tgt.q[j]-q[j]); // 关节位置误差，可替换为轨迹误差
    }
  }

  std::vector<double> compute_tau() override {
    // 不直接使用 compute_tau，周期控制由 step() 驱动
    return std::vector<double>(q.size(), 0.0);
  }

private:
  std::vector<double> kp, kd;
  int N{1000}, idx{0}, iter{0};
  double T_cycle{5.0}, dt{0.005}, alpha{0.3};
  bool running{false}, save_csv{false};
  std::string csv_path;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_start, srv_stop;
  rclcpp::Time t0;
  std::vector<std::vector<double>> ff, err_prev;
};

class ControllerNode : public ILCNode {
public: ControllerNode() : ILCNode() {}
};

} // 命名空间 ctrl 结束
