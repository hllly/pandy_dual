// 作者: hll（联系: 1757853547@qq.com）
// 功能: SE(3) 智能阻抗控制器核心头文件
#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include "se3_math.hpp"

// === 智能阻抗控制（SE(3)）===
// 力感知自适应刚度/阻尼 + 能量罐被动性层；输出任务空间力 w_cmd 与关节力矩 τ=J^T w_cmd
class Se3IntelligentImpedance {
public:
  struct Params {
    Eigen::Matrix<double,6,6> M_d = Eigen::Matrix<double,6,6>::Identity(); // 期望惯量（对角）
    Eigen::Matrix<double,6,6> K_free = (Eigen::Matrix<double,6,6>() <<
        800,0,0, 0,0,0,
        0,800,0, 0,0,0,
        0,0,800, 0,0,0,
        0,0,0, 80,0,0,
        0,0,0, 0,80,0,
        0,0,0, 0,0,80).finished();
    Eigen::Matrix<double,6,6> K_contact = (Eigen::Matrix<double,6,6>() <<
        200,0,0, 0,0,0,
        0,200,0, 0,0,0,
        0,0,200, 0,0,0,
        0,0,0, 30,0,0,
        0,0,0, 0,30,0,
        0,0,0, 0,0,30).finished();
    Eigen::Matrix<double,6,6> D_free = Eigen::Matrix<double,6,6>::Zero();
    Eigen::Matrix<double,6,6> D_contact = Eigen::Matrix<double,6,6>::Zero();
    double zeta = 1.0;  // 自动阻尼比
    Eigen::Matrix<double,6,1> f_low = (Eigen::Matrix<double,6,1>() << 5,5,5, 1.5,1.5,1.5).finished();
    Eigen::Matrix<double,6,1> f_high= (Eigen::Matrix<double,6,1>() << 40,40,40, 6,6,6).finished();
    double dt = 0.002;  // 控制周期
    bool use_energy_tank = true;
    double tank_Emax = 20.0, tank_Emin = 0.1, tank_leak = 1.0;
    Eigen::Matrix<double,6,6> Ki = Eigen::Matrix<double,6,6>::Zero(); // 可选积分
    Eigen::Matrix<double,6,1> eI_limit = (Eigen::Matrix<double,6,1>() << 0.02,0.02,0.02, 0.01,0.01,0.01).finished();
  };

  explicit Se3IntelligentImpedance(const Params& p = Params()) : P(p), tank_E_(p.tank_Emax*0.5) {
    auto is_zero = [](const Eigen::Matrix<double,6,6>& M){ return M.cwiseAbs().maxCoeff() < 1e-12; };
    use_auto_D_ = is_zero(P.D_free) && is_zero(P.D_contact);
  }

  void setParams(const Params& p){ P = p; }
  const Params& params() const { return P; }

  void setDesiredPose(const Eigen::Matrix3d& Rd, const Eigen::Vector3d& pd){ Rd_ = Rd; pd_ = pd; }
  void setDesiredTwist(const Eigen::Matrix<double,6,1>& xi_d){ xi_d_ = xi_d; }
  void setDesiredWrench(const Eigen::Matrix<double,6,1>& w_des){ w_des_ = w_des; }

  // 主循环：输入当前 R,p,xi（与 J 同坐标系），输出 τ 和 w_cmd
  void step(const Eigen::Matrix3d& R, const Eigen::Vector3d& p,
            const Eigen::Matrix<double,6,1>& xi,
            const Eigen::Matrix<double,6,6>& J,   // 示例 6x6；若 6xN 也一样，只用到了 J^T w
            const Eigen::Matrix<double,6,1>& w_meas,
            Eigen::VectorXd& tau_out, Eigen::Matrix<double,6,1>& w_cmd_out)
  {
    // 1) SE(3) 几何误差
    Eigen::Matrix<double,6,1> e = se3::se3Error(R, p, Rd_, pd_);
    // 2) 力误差（w_des - w_meas）
    Eigen::Matrix<double,6,1> ef = w_des_ - w_meas;

    // 3) 自适应刚度/阻尼
    Eigen::Matrix<double,6,6> K = blendMatrix(P.K_free, P.K_contact, ef, P.f_low, P.f_high);
    Eigen::Matrix<double,6,6> D = use_auto_D_
      ? computeAutoD(P.M_d, K, P.zeta) : blendMatrix(P.D_free, P.D_contact, ef, P.f_low, P.f_high);

    // 4) 可选积分（非接触任务）
    eI_ = clampIntegral(eI_ + e * P.dt, P.eI_limit);

    // 5) 任务空间力指令
    Eigen::Matrix<double,6,1> w_cmd = K*e + D*(xi_d_ - xi) + P.Ki*eI_ + w_des_;

    // 6) 能量罐被动性层（限制注入功率）
    if (P.use_energy_tank) {
      const double P_in = w_cmd.dot(xi);
      const double P_max = std::max(0.0, (tank_E_ - P.tank_Emin) / P.dt);
      if (P_in > P_max && P_in > 1e-9) {
        w_cmd *= (P_max / P_in);
      }
      double P_diss = P.tank_leak * xi.squaredNorm();
      tank_E_ = std::clamp(tank_E_ - std::max(0.0, P_in)*P.dt + P_diss*P.dt, P.tank_Emin, P.tank_Emax);
    }

    // 7) 关节力矩
    tau_out = J.transpose() * w_cmd;
    w_cmd_out = w_cmd;
    last_e_ = e;
  }

  Eigen::Matrix<double,6,1> lastError() const { return last_e_; }
  double energyTank() const { return tank_E_; }

private:
  Params P;
  bool use_auto_D_{true};
  Eigen::Matrix3d Rd_ = Eigen::Matrix3d::Identity();
  Eigen::Vector3d pd_ = Eigen::Vector3d::Zero();
  Eigen::Matrix<double,6,1> xi_d_ = Eigen::Matrix<double,6,1>::Zero();
  Eigen::Matrix<double,6,1> w_des_ = Eigen::Matrix<double,6,1>::Zero();
  Eigen::Matrix<double,6,1> eI_ = Eigen::Matrix<double,6,1>::Zero();
  Eigen::Matrix<double,6,1> last_e_ = Eigen::Matrix<double,6,1>::Zero();
  double tank_E_;

  static double smoothstep(double x, double lo, double hi){
    double a = (std::abs(x) - lo) / std::max(1e-9, (hi - lo));
    a = std::clamp(a, 0.0, 1.0);
    return a*a*(3.0 - 2.0*a);
  }
  static Eigen::Matrix<double,6,6> blendMatrix(const Eigen::Matrix<double,6,6>& A,
                                               const Eigen::Matrix<double,6,6>& B,
                                               const Eigen::Matrix<double,6,1>& ef,
                                               const Eigen::Matrix<double,6,1>& lo,
                                               const Eigen::Matrix<double,6,1>& hi){
    Eigen::Matrix<double,6,6> W = Eigen::Matrix<double,6,6>::Zero();
    for(int i=0;i<6;i++){
      double s = smoothstep(ef(i), lo(i), hi(i));
      W(i,i) = s;
    }
    Eigen::Matrix<double,6,6> I = Eigen::Matrix<double,6,6>::Identity();
    return (I - W) * A + W * B;
  }
  static Eigen::Matrix<double,6,6> computeAutoD(const Eigen::Matrix<double,6,6>& M,
                                                const Eigen::Matrix<double,6,6>& K,
                                                double zeta){
    Eigen::Matrix<double,6,6> D = Eigen::Matrix<double,6,6>::Zero();
    for(int i=0;i<6;i++){
      double m = std::max(1e-6, M(i,i));
      double k = std::max(1e-6, K(i,i));
      D(i,i) = 2.0 * zeta * std::sqrt(m * k);
    }
    return D;
  }
  static Eigen::Matrix<double,6,1> clampIntegral(const Eigen::Matrix<double,6,1>& x,
                                                 const Eigen::Matrix<double,6,1>& lim){
    Eigen::Matrix<double,6,1> y;
    for(int i=0;i<6;i++){
      y(i) = std::clamp(x(i), -std::abs(lim(i)), std::abs(lim(i)));
    }
    return y;
  }
};
