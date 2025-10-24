#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <image_transport/image_transport.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <fstream>

// 作者: hll（联系: 1757853547@qq.com）
// 功能: 视觉伺服节点实现（IBVS/PBVS）
#include "ibvs_pbvs_handeye/vs_core.hpp"

using std::placeholders::_1;

class VisualServoNode : public rclcpp::Node {
public:
  VisualServoNode() : Node("ibvs_pbvs_node"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_) {
    // 参数配置
    this->declare_parameter("image_topic", std::string("/camera/color/image_rect"));
    this->declare_parameter("camera_info_topic", std::string("/camera/color/camera_info"));
    this->declare_parameter("aruco.dictionary", std::string("DICT_4X4_50"));
    this->declare_parameter("aruco.marker_length", 0.04); // 单位: 米
    this->declare_parameter("target_id", 0);
    this->declare_parameter("mode", std::string("IBVS")); // 可选值 PBVS
    this->declare_parameter("lambda", 0.8);
    this->declare_parameter("lambda_rot", 0.8);
    this->declare_parameter("base_link", std::string("base_link"));
    this->declare_parameter("ee_link", std::string("tool0"));
    this->declare_parameter("publish_joint_velocity", false);
    this->declare_parameter("robot_description", std::string(""));
    this->declare_parameter("handeye_yaml", std::string(""));
    this->declare_parameter("desired_pose_cam_frame", std::vector<double>{0,0,0, 0,0,0}); // 期望位姿格式 [tx ty tz rx ry rz]（角轴）

    std::string img_topic, info_topic;
    this->get_parameter("image_topic", img_topic);
    this->get_parameter("camera_info_topic", info_topic);
    this->get_parameter("aruco.dictionary", dict_name_);
    this->get_parameter("aruco.marker_length", marker_len_);
    this->get_parameter("target_id", target_id_);
    this->get_parameter("mode", mode_);
    this->get_parameter("lambda", lambda_);
    this->get_parameter("lambda_rot", lambda_rot_);
    this->get_parameter("base_link", base_link_);
    this->get_parameter("ee_link", ee_link_);
    this->get_parameter("publish_joint_velocity", publish_joint_vel_);
    std::string urdf_xml; this->get_parameter("robot_description", urdf_xml);
    this->get_parameter("handeye_yaml", handeye_yaml_);
    auto vdes = this->get_parameter("desired_pose_cam_frame").as_double_array();
    desired_cam_.R = Eigen::Matrix3d::Identity();
    desired_cam_.t = Eigen::Vector3d(vdes[0], vdes[1], vdes[2]);
    // 根据角轴向量求取期望旋转
    Eigen::Vector3d w(vdes[3], vdes[4], vdes[5]);
    double th = w.norm();
    if (th>1e-9){
      Eigen::Vector3d a = w / th;
      Eigen::AngleAxisd aa(th, a);
      desired_cam_.R = aa.toRotationMatrix();
    }

    // 等待 CameraInfo 后初始化内参
    cam_ok_ = false;

    // 可选的 KDL 支持
    if (publish_joint_vel_){
      if (!kdl_.init_from_urdf(urdf_xml, base_link_, ee_link_)){
        RCLCPP_WARN(get_logger(), "KDL init failed; joint velocity will not be published.");
        publish_joint_vel_ = false;
      } else {
        joint_names_ = kdl_.joint_names();
        sub_js_ = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 50,
          std::bind(&VisualServoNode::on_joint_state, this, _1));
        q_.assign(joint_names_.size(), 0.0);
        pub_qdot_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("~joint_velocity_cmd", 10);
      }
    }

    // 若提供手眼标定 YAML 则尝试加载
    if (!handeye_yaml_.empty()){
      std::ifstream f(handeye_yaml_);
      if (f.good()){
        double tx,ty,tz, rx,ry,rz;
        std::string line;
        // 简单解析器，接受形如 tx: ... 的配置行
        std::map<std::string,double> kv;
        while (std::getline(f,line)){
          auto pos = line.find(":");
          if (pos==std::string::npos) continue;
          std::string k = line.substr(0,pos);
          std::string v = line.substr(pos+1);
          try { kv[k] = std::stod(v); } catch(...){}
        }
        if (kv.count("tx")) { he_.t = Eigen::Vector3d(kv["tx"], kv.get("ty",0.0), kv.get("tz",0.0)); }
      }
    }

    // 建立输入输出接口
    it_ = std::make_shared<image_transport::ImageTransport>(shared_from_this());
    sub_cam_ = it_->subscribe(img_topic, 1, std::bind(&VisualServoNode::on_image, this, _1));
    sub_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(info_topic, 10, std::bind(&VisualServoNode::on_info, this, _1));
    pub_twist_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("~ee_velocity_cmd", 10);
    srv_hold_ = this->create_service<std_srvs::srv::Trigger>("~hold",
        [this](auto, auto res){ hold_target_ = true; res->success=true; res->message="hold enabled"; });
    srv_resume_ = this->create_service<std_srvs::srv::Trigger>("~resume",
        [this](auto, auto res){ hold_target_ = false; res->success=true; res->message="hold disabled"; });

    // 初始化 ArUco 字典
    dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    if (dict_name_=="DICT_5X5_100") dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_100);
    // 可按需扩展其他字典

    RCLCPP_INFO(get_logger(), "VS node ready. mode=%s, marker_len=%.3f, target_id=%d", mode_.c_str(), marker_len_, target_id_);
  }

private:
  // 参数与状态
  std::string dict_name_, mode_, base_link_, ee_link_, handeye_yaml_;
  int target_id_{0};
  double marker_len_{0.04};
  double lambda_{0.8}, lambda_rot_{0.8};
  bool publish_joint_vel_{false};
  bool hold_target_{false};

  // 相机相关
  bool cam_ok_{false};
  vs::CameraIntrinsics K_;
  std::shared_ptr<image_transport::ImageTransport> it_;
  image_transport::Subscriber sub_cam_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  cv::Ptr<cv::aruco::Dictionary> dict_;

  // 手眼变换（若未加载则为单位阵）
  vs::Pose he_ = vs::Pose::Identity(); // 末端到相机的位姿 ^eT_c

  // 目标在相机坐标系下的期望位姿
  vs::Pose desired_cam_ = vs::Pose::Identity();

  //KDL 与关节数据
  vs::KDLModel kdl_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_js_;
  std::vector<std::string> joint_names_;
  std::vector<double> q_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_qdot_;

  //TF 相关资源
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  // 发布器与服务
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_twist_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_hold_, srv_resume_;

  void on_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg){
    // 获取一次相机内参，后续不再改写
    K_.fx = msg->k[0]; K_.fy = msg->k[4]; K_.cx = msg->k[2]; K_.cy = msg->k[5];
    cam_ok_ = true;
  }

  void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg){
    // 更新关节位置，用于将相机 twist 映射为关节速度
    if (q_.empty()) return;
    for (size_t i=0;i<msg->name.size(); ++i){
      auto it = std::find(joint_names_.begin(), joint_names_.end(), msg->name[i]);
      if (it==joint_names_.end()) continue;
      size_t k = std::distance(joint_names_.begin(), it);
      if (i<msg->position.size()) q_[k] = msg->position[i];
    }
  }

  vs::Pose pose_from_rvec_tvec(const cv::Vec3d& rvec, const cv::Vec3d& tvec){
    cv::Mat Rcv; cv::Rodrigues(rvec, Rcv);
    vs::Pose P;
    P.R = (Eigen::Matrix3d() << Rcv.at<double>(0,0),Rcv.at<double>(0,1),Rcv.at<double>(0,2),
                                Rcv.at<double>(1,0),Rcv.at<double>(1,1),Rcv.at<double>(1,2),
                                Rcv.at<double>(2,0),Rcv.at<double>(2,1),Rcv.at<double>(2,2)).finished();
    P.t = Eigen::Vector3d(tvec[0], tvec[1], tvec[2]);
    return P;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg){
    if (!cam_ok_) return; // 尚未收到相机内参时跳过
    cv::Mat img = cv_bridge::toCvShare(msg, "mono8")->image;

    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(img, dict_, corners, ids);
    if (ids.empty()) return;

    // 寻找目标标记
    int idx=-1;
    for (size_t i=0;i<ids.size(); ++i) if (ids[i]==target_id_) { idx = static_cast<int>(i); break; }
    if (idx<0) return;

    // 使用已知标记尺寸执行 PnP 位姿估计
    // 标记在目标坐标系下的三维顶点（原点居中且 z=0）
    double s = marker_len_ * 0.5;
    std::vector<cv::Point3f> obj = { {-s, s,0},{ s, s,0},{ s,-s,0},{-s,-s,0} };
    cv::Vec3d rvec, tvec;
    cv::Mat K = (cv::Mat_<double>(3,3) << K_.fx, 0, K_.cx, 0, K_.fy, K_.cy, 0,0,1);
    cv::Mat D = cv::Mat::zeros(1,5, CV_64F);
    bool ok = cv::aruco::estimatePoseSingleMarkers(std::vector<std::vector<cv::Point2f>>{corners[idx]}, marker_len_, K, D, std::vector<cv::Vec3d>{rvec}, std::vector<cv::Vec3d>{tvec});
    if (!ok){
      // 若失败则回退到 solvePnP 解算
      cv::solvePnP(obj, corners[idx], K, D, rvec, tvec);
    }
    vs::Pose T_c_o = pose_from_rvec_tvec(rvec, tvec); // 相机坐标系下的目标（标记）位姿

    //IBVS 期望特征：将期望位姿投影到归一化平面
    std::vector<Eigen::Vector2d> pts, pts_star;
    std::vector<double> depths;
    {
      // 当前归一化坐标
      for (auto& p : corners[idx]){
        double x = (p.x - K_.cx) / K_.fx;
        double y = (p.y - K_.cy) / K_.fy;
        pts.push_back({x,y});
      }
      // 期望归一化坐标：由期望姿态投影
      Eigen::Matrix3d R = desired_cam_.R;
      Eigen::Vector3d t = desired_cam_.t;
      std::vector<Eigen::Vector3d> Pw = { {-s, s,0},{ s, s,0},{ s,-s,0},{-s,-s,0} };
      for (auto& P : Pw){
        Eigen::Vector3d Pc = R * P + t;
        double x = Pc.x()/Pc.z();
        double y = Pc.y()/Pc.z();
        pts_star.push_back({x,y});
        depths.push_back(Pc.z());
      }
    }

    // 计算相机坐标系下的反馈速度
    Eigen::Matrix<double,6,1> v_c;
    if (mode_=="IBVS"){
      v_c = vs::VisualServo::ibvs_step(pts, pts_star, depths, lambda_, 1e-4);
    } else {
      v_c = vs::VisualServo::pbvs_step(T_c_o, desired_cam_, lambda_, lambda_rot_);
    }

    // 将相机速度映射到末端在基坐标系的速度
    //若相机安装在末端，可按 ^eV = Ad_{^eT_c}·v_c，^bV = Ad_{^bT_e}·^eV（仅旋转部分）
    geometry_msgs::msg::TransformStamped T_be;
    try {
      T_be = tf_buffer_.lookupTransform(base_link_, ee_link_, tf2::TimePointZero);
    } catch (const std::exception& e){
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF lookup failed: %s", e.what());
      return;
    }
    vs::Pose T_b_e; // 存储末端姿态
    tf2::Quaternion q; tf2::fromMsg(T_be.transform.rotation, q);
    tf2::Matrix3x3 Rb(q);
    T_b_e.R << Rb[0][0],Rb[0][1],Rb[0][2], Rb[1][0],Rb[1][1],Rb[1][2], Rb[2][0],Rb[2][1],Rb[2][2];
    T_b_e.t = Eigen::Vector3d(T_be.transform.translation.x, T_be.transform.translation.y, T_be.transform.translation.z);

    Eigen::Matrix<double,6,1> v_e = vs::adjoint(he_).cast<double>() * v_c;
    Eigen::Matrix<double,6,1> v_b = vs::adjoint(T_b_e).cast<double>() * v_e;

    // 发布末端速度命令
    geometry_msgs::msg::TwistStamped tw;
    tw.header = msg->header;
    tw.header.frame_id = base_link_;
    tw.twist.linear.x = v_b(0);
    tw.twist.linear.y = v_b(1);
    tw.twist.linear.z = v_b(2);
    tw.twist.angular.x = v_b(3);
    tw.twist.angular.y = v_b(4);
    tw.twist.angular.z = v_b(5);
    if (hold_target_) { tw.twist.linear.x = tw.twist.linear.y = tw.twist.linear.z = 0.0; tw.twist.angular.x = tw.twist.angular.y = tw.twist.angular.z = 0.0; }
    pub_twist_->publish(tw);

    // 可选：通过阻尼最小二乘发布关节速度
    if (publish_joint_vel_ && !q_.empty()){
      Eigen::MatrixXd J = kdl_.jacobian(q_);
      // 基坐标 twist 与关节速度满足 v_b = J(q)·qdot（近似假设雅可比在基坐标系定义）
      Eigen::MatrixXd JJt = J * J.transpose();
      double lam = 1e-3;
      Eigen::MatrixXd pinv = J.transpose() * (JJt + lam*lam*Eigen::MatrixXd::Identity(6,6)).inverse();
      Eigen::VectorXd qdot = pinv * v_b;
      std_msgs::msg::Float64MultiArray out; out.data.resize(qdot.size());
      for (size_t i=0;i<out.data.size();++i) out.data[i] = qdot(i);
      if (hold_target_) for (auto& d : out.data) d = 0.0;
      pub_qdot_->publish(out);
    }
  }
};

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<VisualServoNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
