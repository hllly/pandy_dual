#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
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
// 功能: 手眼标定工具节点
#include "ibvs_pbvs_handeye/vs_core.hpp"

using std::placeholders::_1;

class HandEyeNode : public rclcpp::Node {
public:
  HandEyeNode() : Node("handeye_node"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_) {
    // 参数配置
    this->declare_parameter("image_topic", std::string("/camera/color/image_rect"));
    this->declare_parameter("camera_info_topic", std::string("/camera/color/camera_info"));
    this->declare_parameter("aruco.dictionary", std::string("DICT_4X4_50"));
    this->declare_parameter("aruco.marker_length", 0.04);
    this->declare_parameter("base_link", std::string("base_link"));
    this->declare_parameter("ee_link", std::string("tool0"));
    this->declare_parameter("target_frame", std::string("handeye_target")); // 目标 TF，可选；为空时使用 ArUco PnP
    this->declare_parameter("save_yaml", std::string("handeye_result.yaml"));

    this->get_parameter("image_topic", img_topic_);
    this->get_parameter("camera_info_topic", info_topic_);
    this->get_parameter("aruco.dictionary", dict_name_);
    this->get_parameter("aruco.marker_length", marker_len_);
    this->get_parameter("base_link", base_link_);
    this->get_parameter("ee_link", ee_link_);
    this->get_parameter("target_frame", target_frame_);
    this->get_parameter("save_yaml", save_yaml_);

    it_ = std::make_shared<image_transport::ImageTransport>(shared_from_this());
    sub_img_ = it_->subscribe(img_topic_, 1, std::bind(&HandEyeNode::on_image, this, _1));
    sub_info_= this->create_subscription<sensor_msgs::msg::CameraInfo>(info_topic_, 10, std::bind(&HandEyeNode::on_info, this, _1));

    srv_capture_ = this->create_service<std_srvs::srv::Trigger>("~capture",
      [this](auto, auto res){ captured_ = this->capture_sample(); res->success=captured_; res->message=captured_?"captured":"no target"; });
    srv_calib_ = this->create_service<std_srvs::srv::Trigger>("~calibrate",
      [this](auto, auto res){ bool ok = this->calibrate(); res->success = ok; res->message= ok? "saved to "+save_yaml_ : "failed"; });

    dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    if (dict_name_=="DICT_5X5_100") dict_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_5X5_100);

    RCLCPP_INFO(get_logger(), "HandEye node ready. Save: %s", save_yaml_.c_str());
  }

private:
  std::string img_topic_, info_topic_, dict_name_, base_link_, ee_link_, target_frame_, save_yaml_;
  double marker_len_{0.04};
  bool cam_ok_{false};
  double fx_{0}, fy_{0}, cx_{0}, cy_{0};

  std::shared_ptr<image_transport::ImageTransport> it_;
  image_transport::Subscriber sub_img_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  cv::Ptr<cv::aruco::Dictionary> dict_;

  cv::Mat last_img_;
  rclcpp::Time last_stamp_;

  //OpenCV 手眼标定的样本存储
  std::vector<cv::Mat> R_gripper2base_, t_gripper2base_;
  std::vector<cv::Mat> R_target2cam_, t_target2cam_;

  void on_info(const sensor_msgs::msg::CameraInfo::SharedPtr msg){
    fx_ = msg->k[0]; fy_ = msg->k[4]; cx_ = msg->k[2]; cy_ = msg->k[5];
    cam_ok_ = true;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg){
    last_img_ = cv_bridge::toCvShare(msg, "mono8")->image.clone();
    last_stamp_ = msg->header.stamp;
  }

  bool capture_sample(){
    if (!cam_ok_ || last_img_.empty()) return false;

    // 第一步：通过 TF 获取末端到基座的位姿
    geometry_msgs::msg::TransformStamped T_bg;
    try{
      T_bg = tf_buffer_.lookupTransform(base_link_, ee_link_, tf2::TimePointZero);
    }catch(const std::exception& e){
      RCLCPP_WARN(get_logger(), "TF lookup failed: %s", e.what());
      return false;
    }
    tf2::Quaternion q; tf2::fromMsg(T_bg.transform.rotation, q);
    tf2::Matrix3x3 Rb(q);
    cv::Mat Rgb = (cv::Mat_<double>(3,3) << Rb[0][0],Rb[0][1],Rb[0][2],
                                            Rb[1][0],Rb[1][1],Rb[1][2],
                                            Rb[2][0],Rb[2][1],Rb[2][2]);
    cv::Mat tgb = (cv::Mat_<double>(3,1) << T_bg.transform.translation.x, T_bg.transform.translation.y, T_bg.transform.translation.z);
    R_gripper2base_.push_back(Rgb); t_gripper2base_.push_back(tgb);

    // 第二步：利用 ArUco PnP 求解目标到相机的位姿
    std::vector<int> ids; std::vector<std::vector<cv::Point2f>> corners;
    cv::aruco::detectMarkers(last_img_, dict_, corners, ids);
    if (ids.empty()) return false;

    cv::Mat K = (cv::Mat_<double>(3,3) << fx_,0,cx_, 0,fy_,cy_, 0,0,1);
    cv::Mat D = cv::Mat::zeros(1,5, CV_64F);
    cv::Vec3d rvec, tvec;
    bool ok = cv::aruco::estimatePoseSingleMarkers(corners, marker_len_, K, D, std::vector<cv::Vec3d>{rvec}, std::vector<cv::Vec3d>{tvec});
    if (!ok) {
      cv::solvePnP(std::vector<cv::Point3f>{}, std::vector<cv::Point2f>{}, K, D, rvec, tvec, false, cv::SOLVEPNP_IPPE_SQUARE);
    }
    cv::Mat Rtc; cv::Rodrigues(rvec, Rtc);
    cv::Mat ttc = (cv::Mat_<double>(3,1) << tvec[0], tvec[1], tvec[2]);
    R_target2cam_.push_back(Rtc); t_target2cam_.push_back(ttc);
    RCLCPP_INFO(get_logger(), "Captured sample %zu", R_gripper2base_.size());
    return true;
  }

  bool calibrate(){
    if (R_gripper2base_.size() < 8){
      RCLCPP_WARN(get_logger(), "Need >= 8 samples, have %zu", R_gripper2base_.size());
      return false;
    }
    cv::Mat R_cam2gripper, t_cam2gripper;
    //OpenCV calibrateHandEye：默认使用 Tsai 算法
    cv::calibrateHandEye(R_gripper2base_, t_gripper2base_, R_target2cam_, t_target2cam_,
                         R_cam2gripper, t_cam2gripper, cv::CALIB_HAND_EYE_TSAI);
    // 保存到 YAML
    std::ofstream f(save_yaml_);
    if (!f.good()) return false;
    // 转换为角轴表示
    cv::Mat rvec; cv::Rodrigues(R_cam2gripper, rvec);
    f << "tx: " << t_cam2gripper.at<double>(0) << "\n";
    f << "ty: " << t_cam2gripper.at<double>(1) << "\n";
    f << "tz: " << t_cam2gripper.at<double>(2) << "\n";
    f << "rx: " << rvec.at<double>(0) << "\n";
    f << "ry: " << rvec.at<double>(1) << "\n";
    f << "rz: " << rvec.at<double>(2) << "\n";
    f.close();
    RCLCPP_INFO(get_logger(), "Hand-eye saved to %s", save_yaml_.c_str());
    return true;
  }
};

int main(int argc, char** argv){
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HandEyeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
