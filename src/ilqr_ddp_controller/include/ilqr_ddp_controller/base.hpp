// 作者: hll（联系: 1757853547@qq.com）
// 功能: iLQR/DDP 控制器的公共节点与动力学封装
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
  std::vector<double> viscous;      // 粘性摩擦 Nm·s/rad
  std::vector<double> torque_limit; // 扭矩限制
  std::vector<double> q_min, q_max; // 关节软限位
  std::vector<double> dq_min, dq_max;
  std::vector<double> u_min, u_max; // 加速度限制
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
  // 参数配置
  Params P;
  std::string base_link{"base_link"}, tip_link{"tool0"};
  std::string state_topic{"/joint_states"};
  std::string torque_topic{"torque_cmd"};

  // 动力学与状态缓存
  Dyn dyn;
  std::vector<std::string> order;
  std::vector<double> q, dq;
  Target tgt;
  bool have_state{false}, estop{false};

  // 通信资源
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_traj;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_tau;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_estop, srv_hold;
  rclcpp::TimerBase::SharedPtr timer;

  void init_common(const std::string& banner){
    // 声明参数并加载 URDF，用于建立动力学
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

    auto pad=[&](std::vector<double>& v, double d){ if (v.empty()) v.resize(n, d); if (v.size()==1) v=std::vector<double>(n, v[0]); if (v.size()!=n) v.resize(n, v.back()); };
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
    // 缓存关节状态，首次进入时同步目标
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
    // 使用轨迹末点作为关节期望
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
    // 定时执行控制器，若急停则输出零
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

  // 工具：vector 与 Eigen 之间转换
  Eigen::VectorXd EV(const std::vector<double>& v) const { return Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()); }
  std::vector<double> SV(const Eigen::VectorXd& v) const { return std::vector<double>(v.data(), v.data()+v.size()); }
};

} // 命名空间 oc 结束


namespace oc {

struct ILQRConf {
  int N{30};
  int iters{10};
  double alpha{0.5}; // 线性搜索初始步长
  double reg{1e-6};
  std::vector<double> q_w, dq_w, u_w, qf_w, dqf_w;
};

class ILQRNode : public BaseNode {
public:
  ILQRNode() : BaseNode("ilqr_ddp_controller"){
    N = this->declare_parameter("N", 30);
    iters = this->declare_parameter("iters", 8);
    alpha = this->declare_parameter("alpha", 0.5);
    reg = this->declare_parameter("reg", 1e-6);
    wq = this->declare_parameter("q_weight", std::vector<double>{10.0});
    wdq = this->declare_parameter("dq_weight", std::vector<double>{1.0});
    wu = this->declare_parameter("u_weight", std::vector<double>{0.1});
    wqf= this->declare_parameter("qf_weight", std::vector<double>{50.0});
    wdqf= this->declare_parameter("dqf_weight", std::vector<double>{5.0});
    init_common("iLQR/DDP");
  }

  std::vector<double> compute_tau() override {
    const int n = q.size();
    // 离散动力学：x=[q; dq]，u=ddq，x⁺ = A x + B u
    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(2*n,2*n);
    Eigen::MatrixXd B = Eigen::MatrixXd::Zero(2*n,n);
    for (int i=0;i<n; ++i){ A(i, n+i) = P.dt; B(n+i, i) = 1.0; }

    // 构造代价权重
    auto V = [&](const Eigen::VectorXd& x, bool terminal){
      Eigen::VectorXd wqv = EV(wq); if (wqv.size()!=n) wqv = Eigen::VectorXd::Constant(n, wqv(0));
      Eigen::VectorXd wdqv= EV(wdq);if (wdqv.size()!=n) wdqv= Eigen::VectorXd::Constant(n, wdqv(0));
      Eigen::VectorXd wqfv= EV(wqf);if (wqfv.size()!=n) wqfv= Eigen::VectorXd::Constant(n, wqfv(0));
      Eigen::VectorXd wdqfv=EV(wdqf);if (wdqfv.size()!=n) wdqfv= Eigen::VectorXd::Constant(n, wdqfv(0));
      Eigen::VectorXd e = x - xref;
      double J=0;
      if (terminal){
        J += 0.5 * (e.head(n).cwiseProduct(wqfv).cwiseProduct(e.head(n))).sum();
        J += 0.5 * (e.tail(n).cwiseProduct(wdqfv).cwiseProduct(e.tail(n))).sum();
      }else{
        J += 0.5 * (e.head(n).cwiseProduct(wqv).cwiseProduct(e.head(n))).sum();
        J += 0.5 * (e.tail(n).cwiseProduct(wdqv).cwiseProduct(e.tail(n))).sum();
      }
      return J;
    };
    Eigen::VectorXd wuv = EV(wu); if (wuv.size()!=n) wuv = Eigen::VectorXd::Constant(n, wuv(0));

    // 初始化名义轨迹
    Eigen::VectorXd x0(2*n); x0 << EV(q), EV(dq);
    xref.resize(2*n); xref << EV(tgt.q), EV(tgt.qd);
    std::vector<Eigen::VectorXd> x(N+1, Eigen::VectorXd::Zero(2*n));
    std::vector<Eigen::VectorXd> u(N, Eigen::VectorXd::Zero(n));
    x[0] = x0;
    for (int k=0;k<N; ++k){ x[k+1] = A*x[k] + B*u[k]; }

    for (int it=0; it<iters; ++it){
      // 代价值函数的二次近似（线性系统可退化为 LQR）
      Eigen::MatrixXd Vx = (x.back()-xref);
      Eigen::MatrixXd Vxx = Eigen::MatrixXd::Zero(2*n,2*n);
      // 终端权重
      Eigen::VectorXd wqfv= EV(wqf); if (wqfv.size()!=n) wqfv = Eigen::VectorXd::Constant(n, wqfv(0));
      Eigen::VectorXd wdqfv= EV(wdqf); if (wdqfv.size()!=n) wdqfv = Eigen::VectorXd::Constant(n, wdqfv(0));
      Vx.setZero(2*n,1);
      Vx.topRows(n) = (x.back().head(n)-xref.head(n)).cwiseProduct(wqfv);
      Vx.bottomRows(n) = (x.back().tail(n)-xref.tail(n)).cwiseProduct(wdqfv);
      Vxx.setZero();
      Vxx.topLeftCorner(n,n) = wqfv.asDiagonal();
      Vxx.bottomRightCorner(n,n) = wdqfv.asDiagonal();

      std::vector<Eigen::MatrixXd> K(N, Eigen::MatrixXd::Zero(n,2*n));
      std::vector<Eigen::VectorXd> k(N, Eigen::VectorXd::Zero(n));

      for (int kidx=N-1; kidx>=0; --kidx){
        // 阶段代价的二次形式
        Eigen::VectorXd wqv = EV(wq); if (wqv.size()!=n) wqv = Eigen::VectorXd::Constant(n, wqv(0));
        Eigen::VectorXd wdqv= EV(wdq);if (wdqv.size()!=n) wdqv= Eigen::VectorXd::Constant(n, wdqv(0));
        Eigen::MatrixXd Qx = Eigen::VectorXd((x[kidx]-xref).head(n).cwiseProduct(wqv)).asDiagonal().rowwise().sum(); // 仅用于推导，实际未使用
        Eigen::MatrixXd Qxx = Eigen::MatrixXd::Zero(2*n,2*n);
        Qxx.topLeftCorner(n,n) = wqv.asDiagonal();
        Qxx.bottomRightCorner(n,n) = wdqv.asDiagonal();
        Eigen::MatrixXd Quu = wuv.asDiagonal() + B.transpose()*Vxx*B + reg*Eigen::MatrixXd::Identity(n,n);
        Eigen::MatrixXd Qux = B.transpose()*Vxx*A;
        Eigen::VectorXd Qxv = Qxx*(x[kidx]-xref) + A.transpose()*Vx;
        Eigen::VectorXd Qu = wuv.cwiseProduct(u[kidx]) + B.transpose()*Vx;

        Eigen::MatrixXd Quu_inv = Quu.inverse();
        K[kidx] = - Quu_inv * Qux;
        k[kidx] = - Quu_inv * Qu;

        // 价值函数递推
        Vx = Qxv + K[kidx].transpose()*Quu*k[kidx] + K[kidx].transpose()*Qu + Qux.transpose()*k[kidx];
        Vxx = Qxx + K[kidx].transpose()*Quu*K[kidx] + K[kidx].transpose()*Qux + Qux.transpose()*K[kidx];
        // 对称化确保数值稳定
        Vxx = 0.5*(Vxx + Vxx.transpose());
      }

      // 进行线搜索的前向滚动
      double bestJ = 1e18; std::vector<Eigen::VectorXd> x_new(N+1), u_new(N);
      for (int a=0;a<5; ++a){
        double aa = std::pow(alpha, a);
        x_new[0] = x0;
        double J=0;
        for (int kidx=0;kidx<N; ++kidx){
          u_new[kidx] = u[kidx] + aa*k[kidx] + K[kidx]*(x_new[kidx] - x[kidx]);
          // 对控制输入施加加速度限制
          for (int i=0;i<n;++i){
            u_new[kidx](i) = std::min(std::max(u_new[kidx](i), P.u_min[i]), P.u_max[i]);
          }
          x_new[kidx+1] = A*x_new[kidx] + B*u_new[kidx];
          // 对状态施加边界限制
          for (int i=0;i<n;++i){
            x_new[kidx+1](i) = std::min(std::max(x_new[kidx+1](i), P.q_min[i]), P.q_max[i]);
            x_new[kidx+1](n+i) = std::min(std::max(x_new[kidx+1](n+i), P.dq_min[i]), P.dq_max[i]);
          }
          // 累计阶段代价
          Eigen::VectorXd e = x_new[kidx] - xref;
          J += 0.5*(e.array()*e.array()).matrix().sum();
          J += 0.5*(wuv.cwiseProduct(u_new[kidx].cwiseAbs())).sum();
        }
        J += 0.5*(x_new.back()-xref).squaredNorm();
        if (J < bestJ){ bestJ = J; x = x_new; u = u_new; }
      }
    }

    // 取第一步控制
    Eigen::VectorXd ddq = u[0];
    // 映射为关节力矩
    Eigen::MatrixXd M; Eigen::VectorXd C, G;
    dyn.compute(q, dq, M, C, G);
    Eigen::VectorXd Fv = EV(P.viscous).cwiseProduct(EV(dq));
    Eigen::VectorXd tau = M * ddq + C + G + Fv;
    return SV(tau);
  }

private:
  int N{30}, iters{8};
  double alpha{0.5}, reg{1e-6};
  std::vector<double> wq, wdq, wu, wqf, wdqf;
  Eigen::VectorXd xref;
};

class ControllerNode : public ILQRNode {
public: ControllerNode() : ILQRNode() {}
};

} // 命名空间 oc 结束
