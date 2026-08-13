/*
 * oldsix
 *
 * Single-process mission controller.
 * The line follower, QR reader, multi-point navigator and yellow-channel
 * controller are compiled into this translation unit. The state machine
 * creates the active module in-process and gives it that module's own YAML.
 */

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "ai_msgs/msg/perception_targets.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

// Embedded module implementations. Each module keeps its own ROS node and parameter namespace.

// pure_line_follower.cpp
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include "ai_msgs/msg/perception_targets.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
geometry_msgs::msg::Twist oldsix_pure_line_make_stopped_twist()
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = 0.0;
  twist.angular.z = 0.0;
  return twist;
}
}  // namespace

class PPriorityLineFollower : public rclcpp::Node
{
public:
  explicit PPriorityLineFollower(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("p_priority_line_follower", options)
  {
    loadParameters();

    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    target_sub_ = create_subscription<ai_msgs::msg::PerceptionTargets>(
      input_topic_,
      10,
      std::bind(&PPriorityLineFollower::targetCallback, this, std::placeholders::_1));

    const auto publish_period = std::chrono::duration<double>(1.0 / cmd_vel_publish_hz_);
    cmd_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(publish_period),
      std::bind(&PPriorityLineFollower::cmdTimerCallback, this));

    RCLCPP_INFO(
      get_logger(),
      "pure_line_follower started: input_topic=%s cmd_vel_topic=%s image=%dx%d "
      "p_priority=%s obstacle_label=%s",
      input_topic_.c_str(),
      cmd_vel_topic_.c_str(),
      image_width_,
      image_height_,
      enable_p_priority_ ? "true" : "false",
      obstacle_label_.c_str());
  }

private:
  enum class MotionState
  {
    LINE_FOLLOWING,
    OBSTACLE_AVOIDING,
    RETURN_TO_LINE
  };

  enum class TurnDirection
  {
    LEFT,
    RIGHT,
    UNKNOWN
  };

  struct FollowTarget
  {
    int center_x{0};
    int center_y{0};
    int area{0};
    float confidence{0.0F};
    std::string label;
  };

  struct ObstacleTarget
  {
    int center_x{0};
    int left{0};
    int right{0};
    int bottom{0};
    float confidence{0.0F};
  };

  void loadParameters()
  {
    input_topic_ = declare_parameter<std::string>("input_topic", input_topic_);
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", cmd_vel_topic_);
    image_width_ = std::max(1, declareIntParameter("image_width", image_width_));
    image_height_ = std::max(1, declareIntParameter("image_height", image_height_));
    confidence_threshold_ = declare_parameter<double>("confidence_threshold", confidence_threshold_);
    point_label_ = declare_parameter<std::string>("point_label", point_label_);
    point_confidence_threshold_ =
      declare_parameter<double>("point_confidence_threshold", confidence_threshold_);
    enable_p_priority_ = declare_parameter<bool>("enable_p_priority", enable_p_priority_);
    p_label_ = declare_parameter<std::string>("p_label", p_label_);
    p_confidence_threshold_ =
      declare_parameter<double>("p_confidence_threshold", p_confidence_threshold_);
    linear_speed_ = std::max(0.0, declare_parameter<double>("linear_speed", linear_speed_));
    angular_ratio_ = std::max(0.0, declare_parameter<double>("angular_ratio", angular_ratio_));
    max_angular_velocity_ =
      std::max(0.0, declare_parameter<double>("max_angular_velocity", max_angular_velocity_));
    cmd_vel_publish_hz_ =
      std::max(1.0, declare_parameter<double>("cmd_vel_publish_hz", cmd_vel_publish_hz_));
    dead_zone_px_ = std::max(0, declareIntParameter("dead_zone_px", dead_zone_px_));
    kp_ = declare_parameter<double>("Kp", kp_);
    ki_ = declare_parameter<double>("Ki", ki_);
    kd_ = declare_parameter<double>("Kd", kd_);
    stop_on_lost_ = declare_parameter<bool>("stop_on_lost", stop_on_lost_);

    obstacle_label_ = declare_parameter<std::string>("obstacle_label", obstacle_label_);
    obstacle_confidence_threshold_ =
      declare_parameter<double>("obstacle_confidence_threshold", obstacle_confidence_threshold_);
    bottom_threshold_ = std::max(0, declareIntParameter("bottom_threshold", bottom_threshold_));
    effective_area_left_ = std::max(0, declareIntParameter("effective_area_left", effective_area_left_));
    effective_area_right_ =
      std::max(0, declareIntParameter("effective_area_right", effective_area_right_));
    if (effective_area_right_ < effective_area_left_) {
      std::swap(effective_area_left_, effective_area_right_);
    }
    avoid_deviation_threshold_ =
      std::max(1, declareIntParameter("avoid_deviation_threshold", avoid_deviation_threshold_));
    avoid_angular_ratio_ =
      std::max(0.0, declare_parameter<double>("avoid_angular_ratio", avoid_angular_ratio_));
    avoid_linear_speed_ =
      std::max(0.0, declare_parameter<double>("avoid_linear_speed", avoid_linear_speed_));
    safe_duration_obstacle_ =
      std::max(0.0, declare_parameter<double>("safe_duration_obstacle", safe_duration_obstacle_));
    return_duration_left_ =
      std::max(0.0, declare_parameter<double>("return_duration_left", return_duration_left_));
    return_duration_right_ =
      std::max(0.0, declare_parameter<double>("return_duration_right", return_duration_right_));
    return_linear_speed_ =
      std::max(0.0, declare_parameter<double>("return_linear_speed", return_linear_speed_));
    return_angular_speed_left_ =
      std::max(0.0, declare_parameter<double>("return_angular_speed_left", return_angular_speed_left_));
    return_angular_speed_right_ =
      std::max(0.0, declare_parameter<double>("return_angular_speed_right", return_angular_speed_right_));
  }

  int declareIntParameter(const std::string &name, int default_value)
  {
    return static_cast<int>(declare_parameter<int64_t>(name, default_value));
  }

  void targetCallback(const ai_msgs::msg::PerceptionTargets::SharedPtr msg)
  {
    FollowTarget best_p;
    FollowTarget best_point;
    ObstacleTarget best_obstacle;
    bool found_p = false;
    bool found_point = false;
    bool found_obstacle = false;

    for (const auto &target : msg->targets) {
      if (target.rois.empty()) {
        continue;
      }

      const auto &roi = target.rois.front();
      const auto &rect = roi.rect;
      const int center_x = rect.x_offset + rect.width / 2;
      const int center_y = rect.y_offset + rect.height / 2;
      const int area = static_cast<int>(rect.width) * static_cast<int>(rect.height);

      if (enable_p_priority_ && target.type == p_label_) {
        if (roi.confidence <= p_confidence_threshold_) {
          continue;
        }
        if (!found_p || area > best_p.area) {
          best_p.center_x = center_x;
          best_p.center_y = center_y;
          best_p.area = area;
          best_p.confidence = roi.confidence;
          best_p.label = target.type;
          found_p = true;
        }
        continue;
      }

      if (target.type == point_label_) {
        if (roi.confidence <= point_confidence_threshold_) {
          continue;
        }
        if (!found_point || center_y < best_point.center_y) {
          best_point.center_x = center_x;
          best_point.center_y = center_y;
          best_point.area = area;
          best_point.confidence = roi.confidence;
          best_point.label = target.type;
          found_point = true;
        }
        continue;
      }

      if (target.type == obstacle_label_) {
        if (roi.confidence <= obstacle_confidence_threshold_) {
          continue;
        }
        const int bottom = rect.y_offset + rect.height;
        if (!found_obstacle || bottom > best_obstacle.bottom) {
          best_obstacle.center_x = center_x;
          best_obstacle.left = rect.x_offset;
          best_obstacle.right = rect.x_offset + rect.width;
          best_obstacle.bottom = bottom;
          best_obstacle.confidence = roi.confidence;
          found_obstacle = true;
        }
      }
    }

    if (found_p) {
      latest_target_ = best_p;
      has_latest_target_ = true;
    } else if (found_point) {
      latest_target_ = best_point;
      has_latest_target_ = true;
    } else {
      has_latest_target_ = false;
    }

    has_latest_obstacle_ = found_obstacle;
    if (found_obstacle) {
      latest_obstacle_ = best_obstacle;
      RCLCPP_INFO_THROTTLE(
        get_logger(),
        *get_clock(),
        1000,
        "obstacle: x=[%d,%d] bottom=%d area=[%d,%d] active=%s",
        best_obstacle.left,
        best_obstacle.right,
        best_obstacle.bottom,
        effective_area_left_,
        effective_area_right_,
        isObstacleActive(best_obstacle) ? "true" : "false");
    }
  }

  void cmdTimerCallback()
  {
    const bool obstacle_active = has_latest_obstacle_ && isObstacleActive(latest_obstacle_);

    if (motion_state_ == MotionState::OBSTACLE_AVOIDING) {
      handleObstacleAvoiding(obstacle_active);
      return;
    }

    if (motion_state_ == MotionState::RETURN_TO_LINE) {
      if (obstacle_active) {
        enterObstacleAvoiding();
        publishObstacleAvoidCommand(latest_obstacle_);
        return;
      }
      publishReturnToLineCommand();
      return;
    }

    if (obstacle_active) {
      enterObstacleAvoiding();
      publishObstacleAvoidCommand(latest_obstacle_);
      return;
    }

    if (!has_latest_target_) {
      handleLostTarget();
      return;
    }

    publishLineCommand(latest_target_);
  }

  void handleObstacleAvoiding(bool obstacle_active)
  {
    if (!obstacle_in_buffer_) {
      if (obstacle_active) {
        publishObstacleAvoidCommand(latest_obstacle_);
        return;
      }
      obstacle_in_buffer_ = true;
      obstacle_buffer_start_time_ = get_clock()->now();
      RCLCPP_INFO(get_logger(), "obstacle lost or inactive, entering safety buffer");
    }

    if ((get_clock()->now() - obstacle_buffer_start_time_).seconds() >= safe_duration_obstacle_) {
      motion_state_ = MotionState::RETURN_TO_LINE;
      obstacle_in_buffer_ = false;
      obstacle_return_start_time_ = get_clock()->now();
      RCLCPP_INFO(get_logger(), "obstacle safety buffer finished, returning to line");
      publishReturnToLineCommand();
      return;
    }

    geometry_msgs::msg::Twist twist;
    twist.linear.x = avoid_linear_speed_;
    twist.angular.z = 0.0;
    cmd_vel_pub_->publish(twist);
  }

  void enterObstacleAvoiding()
  {
    motion_state_ = MotionState::OBSTACLE_AVOIDING;
    obstacle_in_buffer_ = false;
    last_avoid_angular_z_ = 0.0;
    resetLinePid();
    RCLCPP_INFO(get_logger(), "detected obstacle, entering obstacle avoidance");
  }

  bool isObstacleInEffectiveArea(const ObstacleTarget &obstacle) const
  {
    return obstacle.right > effective_area_left_ && obstacle.left < effective_area_right_;
  }

  bool isObstacleActive(const ObstacleTarget &obstacle) const
  {
    return obstacle.bottom >= bottom_threshold_ && isObstacleInEffectiveArea(obstacle);
  }

  void publishObstacleAvoidCommand(const ObstacleTarget &obstacle)
  {
    const double image_center_x = static_cast<double>(image_width_) / 2.0;
    double deviation = static_cast<double>(obstacle.center_x) - image_center_x;
    if (std::abs(deviation) < static_cast<double>(avoid_deviation_threshold_)) {
      deviation = deviation >= 0.0 ?
        static_cast<double>(avoid_deviation_threshold_) :
        -static_cast<double>(avoid_deviation_threshold_);
    }

    const double distance_factor =
      1.0 - std::clamp(static_cast<double>(obstacle.bottom) / static_cast<double>(image_height_), 0.0, 1.0);
    const double sensitivity = 1.0 + (2.0 * distance_factor);
    double angular_z = avoid_angular_ratio_ * sensitivity * 700.0 / deviation;
    angular_z = std::clamp(angular_z, -max_angular_velocity_, max_angular_velocity_);

    const double angular_diff = std::abs(angular_z - last_avoid_angular_z_);
    if (angular_diff > 4.0) {
      angular_z = last_avoid_angular_z_;
    } else {
      last_avoid_angular_z_ = angular_z;
    }

    if (!first_avoid_recorded_) {
      first_avoid_abs_angular_ = std::abs(angular_z);
      first_avoid_recorded_ = true;
    }
    last_avoid_direction_ = angular_z < 0.0 ? TurnDirection::RIGHT : TurnDirection::LEFT;

    geometry_msgs::msg::Twist twist;
    twist.linear.x = avoid_linear_speed_ * (1.0 - distance_factor * 0.5);
    twist.angular.z = angular_z;
    cmd_vel_pub_->publish(twist);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      500,
      "avoid obstacle: center_x=%d bottom=%d deviation=%.1f linear=%.2f angular=%.2f",
      obstacle.center_x,
      obstacle.bottom,
      deviation,
      twist.linear.x,
      twist.angular.z);
  }

  void publishReturnToLineCommand()
  {
    const bool last_turn_left = last_avoid_direction_ == TurnDirection::LEFT;
    const double duration = last_turn_left ? return_duration_left_ : return_duration_right_;
    const double ratio = last_turn_left ? return_angular_speed_left_ : return_angular_speed_right_;

    if ((get_clock()->now() - obstacle_return_start_time_).seconds() >= duration) {
      motion_state_ = MotionState::LINE_FOLLOWING;
      obstacle_in_buffer_ = false;
      first_avoid_recorded_ = false;
      first_avoid_abs_angular_ = 0.0;
      last_avoid_angular_z_ = 0.0;
      last_avoid_direction_ = TurnDirection::UNKNOWN;
      resetLinePid();
      RCLCPP_INFO(get_logger(), "return to line finished, back to line following");
      return;
    }

    double angular_z = first_avoid_abs_angular_ * ratio;
    if (last_turn_left) {
      angular_z = -angular_z;
    }
    angular_z = std::clamp(angular_z, -max_angular_velocity_, max_angular_velocity_);

    geometry_msgs::msg::Twist twist;
    twist.linear.x = return_linear_speed_;
    twist.angular.z = angular_z;
    cmd_vel_pub_->publish(twist);
  }

  void handleLostTarget()
  {
    resetLinePid();
    if (stop_on_lost_) {
      cmd_vel_pub_->publish(oldsix_pure_line_make_stopped_twist());
    }

    RCLCPP_WARN_THROTTLE(
      get_logger(),
      *get_clock(),
      1000,
      "no valid %s/%s target; %s",
      enable_p_priority_ ? p_label_.c_str() : "",
      point_label_.c_str(),
      stop_on_lost_ ? "publishing stop" : "keeping previous command");
  }

  void publishLineCommand(const FollowTarget &target)
  {
    const double image_center_x = static_cast<double>(image_width_) / 2.0;
    double error_px = image_center_x - static_cast<double>(target.center_x);
    if (std::abs(error_px) < static_cast<double>(dead_zone_px_)) {
      error_px = 0.0;
    }

    const double pid_error = angular_ratio_ * error_px / std::max(1.0, image_center_x);
    const rclcpp::Time now = get_clock()->now();
    double dt = line_pid_initialized_ ? (now - line_last_time_).seconds() : 0.05;
    if (dt <= 1e-6) {
      dt = 0.05;
    }

    line_error_sum_ += pid_error * dt;
    const double error_diff = line_pid_initialized_ ? (pid_error - line_last_error_) / dt : 0.0;
    const double output = kp_ * pid_error + ki_ * line_error_sum_ + kd_ * error_diff;
    const double angular_z = std::clamp(output, -max_angular_velocity_, max_angular_velocity_);

    line_last_error_ = pid_error;
    line_last_time_ = now;
    line_pid_initialized_ = true;

    geometry_msgs::msg::Twist twist;
    twist.linear.x = linear_speed_;
    twist.angular.z = angular_z;
    cmd_vel_pub_->publish(twist);

    RCLCPP_INFO_THROTTLE(
      get_logger(),
      *get_clock(),
      500,
      "line follow: target=%s center=(%d,%d) area=%d conf=%.2f error_px=%.1f "
      "pid=%.3f linear=%.2f angular=%.2f",
      target.label.c_str(),
      target.center_x,
      target.center_y,
      target.area,
      target.confidence,
      error_px,
      pid_error,
      twist.linear.x,
      twist.angular.z);
  }

  void resetLinePid()
  {
    line_last_error_ = 0.0;
    line_error_sum_ = 0.0;
    line_pid_initialized_ = false;
  }

  std::string input_topic_{"dnn_node_sample"};
  std::string cmd_vel_topic_{"/cmd_vel"};
  int image_width_{640};
  int image_height_{480};
  double confidence_threshold_{0.7};
  std::string point_label_{"point"};
  double point_confidence_threshold_{0.7};
  bool enable_p_priority_{true};
  std::string p_label_{"P"};
  double p_confidence_threshold_{0.7};
  double linear_speed_{0.6};
  double angular_ratio_{0.8};
  double max_angular_velocity_{0.8};
  double cmd_vel_publish_hz_{20.0};
  int dead_zone_px_{30};
  double kp_{0.8};
  double ki_{0.0};
  double kd_{0.7};
  bool stop_on_lost_{true};

  std::string obstacle_label_{"tong"};
  double obstacle_confidence_threshold_{0.7};
  int bottom_threshold_{300};
  int effective_area_left_{180};
  int effective_area_right_{460};
  int avoid_deviation_threshold_{50};
  double avoid_angular_ratio_{0.05};
  double avoid_linear_speed_{0.3};
  double safe_duration_obstacle_{0.5};
  double return_duration_left_{0.7};
  double return_duration_right_{0.7};
  double return_linear_speed_{0.5};
  double return_angular_speed_left_{0.5};
  double return_angular_speed_right_{1.0};

  MotionState motion_state_{MotionState::LINE_FOLLOWING};
  bool obstacle_in_buffer_{false};
  rclcpp::Time obstacle_buffer_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time obstacle_return_start_time_{0, 0, RCL_ROS_TIME};
  double first_avoid_abs_angular_{0.0};
  double last_avoid_angular_z_{0.0};
  bool first_avoid_recorded_{false};
  TurnDirection last_avoid_direction_{TurnDirection::UNKNOWN};

  double line_last_error_{0.0};
  double line_error_sum_{0.0};
  rclcpp::Time line_last_time_{0, 0, RCL_ROS_TIME};
  bool line_pid_initialized_{false};
  FollowTarget latest_target_;
  bool has_latest_target_{false};
  ObstacleTarget latest_obstacle_;
  bool has_latest_obstacle_{false};

  rclcpp::Subscription<ai_msgs::msg::PerceptionTargets>::SharedPtr target_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
};

// qr_approach_reader.cpp
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cctype>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"

#include <opencv2/opencv.hpp>
#include <opencv2/wechat_qrcode.hpp>

#ifdef QR_APPROACH_HAS_ZBAR
#include <zbar.h>
#endif

namespace
{
geometry_msgs::msg::Twist oldsix_qr_make_stopped_twist()
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = 0.0;
  twist.angular.z = 0.0;
  return twist;
}
}  // namespace

class QrApproachReader : public rclcpp::Node
{
public:
  explicit QrApproachReader(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("qr_approach_reader", options)
  {
    loadParameters();
    initWeChatModel();
    initZBarScanner();

    result_pub_ = create_publisher<std_msgs::msg::String>(output_topic_, 1);
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      input_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&QrApproachReader::imageCallback, this, std::placeholders::_1));

    const auto cmd_period = std::chrono::duration<double>(1.0 / cmd_vel_publish_hz_);
    cmd_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(cmd_period),
      std::bind(&QrApproachReader::cmdTimerCallback, this));

    processing_thread_ = std::thread(&QrApproachReader::processingLoop, this);

    RCLCPP_INFO(
      get_logger(),
      "qr_approach_reader started: input=%s result=%s cmd_vel=%s publish_hz=%.1f",
      input_topic_.c_str(),
      output_topic_.c_str(),
      cmd_vel_topic_.c_str(),
      cmd_vel_publish_hz_);
  }

  ~QrApproachReader() override
  {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      stop_processing_ = true;
    }
    queue_cv_.notify_all();

    if (processing_thread_.joinable()) {
      processing_thread_.join();
    }
  }

private:
  struct QrLocation
  {
    bool valid{false};
    double center_x{0.0};
    double center_y{0.0};
    int image_width{0};
    int image_height{0};
  };

  struct DecodeResult
  {
    bool decoded{false};
    bool located{false};
    std::string text;
    QrLocation location;
  };

  void loadParameters()
  {
    model_path_ = declare_parameter<std::string>("model_path", model_path_);
    if (model_path_.empty()) {
      model_path_ = defaultModelPath();
    }

    input_topic_ = declare_parameter<std::string>("input_topic", input_topic_);
    output_topic_ = declare_parameter<std::string>("output_topic", output_topic_);
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", cmd_vel_topic_);
    declare_parameter<std::string>("last_qr_code_result", "");

    process_interval_s_ = std::max(0.0, declare_parameter<double>("process_interval_s", process_interval_s_));
    cmd_vel_publish_hz_ = std::max(1.0, declare_parameter<double>("cmd_vel_publish_hz", cmd_vel_publish_hz_));
    linear_speed_ = std::max(0.0, declare_parameter<double>("linear_speed", linear_speed_));
    angular_gain_ = std::max(0.0, declare_parameter<double>("angular_gain", angular_gain_));
    max_angular_z_ = std::max(0.0, declare_parameter<double>("max_angular_z", max_angular_z_));
    deadband_px_ = std::max(0, static_cast<int>(declare_parameter<int>("deadband_px", deadband_px_)));
    stop_on_lost_ = declare_parameter<bool>("stop_on_lost", stop_on_lost_);
    stop_after_decode_ = declare_parameter<bool>("stop_after_decode", stop_after_decode_);
    wechat_scale_ = declare_parameter<double>("wechat_scale", wechat_scale_);
    if (wechat_scale_ <= 0.0) {
      wechat_scale_ = 1.0;
    }
    wechat_full_resolution_retry_ =
      declare_parameter<bool>("wechat_full_resolution_retry", wechat_full_resolution_retry_);
    zbar_qrcode_only_ = declare_parameter<bool>("zbar_qrcode_only", zbar_qrcode_only_);
  }

  std::string defaultModelPath() const
  {
    try {
      return ament_index_cpp::get_package_share_directory("liu_dine") + "/model";
    } catch (const std::exception &) {
      return "/home/sunrise/niubi_ws/src/liu_dine/model";
    }
  }

  void initWeChatModel()
  {
    std::string path = model_path_;
    if (!path.empty() && path.back() != '/') {
      path += '/';
    }

    const std::string detect_prototxt = path + "detect.prototxt";
    const std::string detect_caffe_model = path + "detect.caffemodel";
    const std::string sr_prototxt = path + "sr.prototxt";
    const std::string sr_caffe_model = path + "sr.caffemodel";

    try {
      wechat_detector_ = cv::makePtr<cv::wechat_qrcode::WeChatQRCode>(
        detect_prototxt, detect_caffe_model, sr_prototxt, sr_caffe_model);
      RCLCPP_INFO(get_logger(), "WeChatQRCode model loaded from %s", model_path_.c_str());
    } catch (const cv::Exception &error) {
      RCLCPP_ERROR(get_logger(), "WeChatQRCode model load failed: %s", error.what());
    } catch (const std::exception &error) {
      RCLCPP_ERROR(get_logger(), "WeChatQRCode model load failed: %s", error.what());
    }
  }

  void initZBarScanner()
  {
#ifdef QR_APPROACH_HAS_ZBAR
    try {
      if (zbar_qrcode_only_) {
        zbar_scanner_.set_config(zbar::ZBAR_NONE, zbar::ZBAR_CFG_ENABLE, 0);
        zbar_scanner_.set_config(zbar::ZBAR_QRCODE, zbar::ZBAR_CFG_ENABLE, 1);
      } else {
        zbar_scanner_.set_config(zbar::ZBAR_NONE, zbar::ZBAR_CFG_ENABLE, 1);
      }
      RCLCPP_INFO(get_logger(), "ZBar scanner enabled");
    } catch (const std::exception &error) {
      RCLCPP_ERROR(get_logger(), "ZBar initialization failed: %s", error.what());
    }
#else
    RCLCPP_WARN(get_logger(), "ZBar development files not found at build time; using WeChatQRCode only");
#endif
  }

  void imageCallback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (stop_after_decode_ && decoded_.load()) {
      return;
    }

    const auto now = this->now();
    if ((now - last_image_time_).seconds() < process_interval_s_) {
      return;
    }
    last_image_time_ = now;

    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      latest_frame_ = msg;
      has_new_frame_ = true;
    }
    queue_cv_.notify_one();
  }

  void processingLoop()
  {
    while (true) {
      sensor_msgs::msg::Image::SharedPtr frame;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait(lock, [this] {
          return has_new_frame_ || stop_processing_;
        });

        if (stop_processing_) {
          return;
        }

        frame = latest_frame_;
        has_new_frame_ = false;
      }

      if (frame) {
        processImage(frame);
      }
    }
  }

  void processImage(const sensor_msgs::msg::Image::SharedPtr &msg)
  {
    cv::Mat gray;
    if (!extractGrayImage(msg, gray)) {
      clearLocation();
      return;
    }

    DecodeResult result = decodeWithZBar(gray);
    if (!result.decoded) {
      result = decodeWithWeChat(gray);
    }

    if (
      !result.decoded &&
      wechat_full_resolution_retry_ &&
      std::abs(wechat_scale_ - 1.0) > 1e-6)
    {
      result = decodeWithWeChat(gray, 1.0);
    }

    if (result.located) {
      updateLocation(result.location);
    } else {
      clearLocation();
    }

    if (result.decoded) {
      publishDecodedResult(result.text);
    }
  }

  std::string normalizeEncoding(std::string encoding) const
  {
    std::transform(
      encoding.begin(),
      encoding.end(),
      encoding.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return encoding;
  }

  bool extractGrayImage(const sensor_msgs::msg::Image::SharedPtr &msg, cv::Mat &gray)
  {
    if (!msg) {
      return false;
    }

    const std::string encoding = normalizeEncoding(msg->encoding);
    const int width = static_cast<int>(msg->width);
    const int height = static_cast<int>(msg->height);
    const size_t step = msg->step > 0 ? msg->step : msg->width;

    if (width <= 0 || height <= 0 || step < static_cast<size_t>(width)) {
      RCLCPP_ERROR(get_logger(), "invalid image size: %dx%d step=%zu", width, height, step);
      return false;
    }

    if (encoding == "nv12" || encoding == "nv21" || encoding == "mono8" || encoding == "8uc1") {
      const size_t required_size = step * static_cast<size_t>(height);
      if (msg->data.size() < required_size) {
        RCLCPP_ERROR(
          get_logger(),
          "invalid %s image data size: %zu, expected at least %zu",
          msg->encoding.c_str(),
          msg->data.size(),
          required_size);
        return false;
      }

      cv::Mat gray_view(height, width, CV_8UC1, const_cast<uint8_t *>(msg->data.data()), step);
      gray = gray_view.clone();
      return true;
    }

    if (encoding == "bgr8" || encoding == "rgb8" || encoding == "bgra8" || encoding == "rgba8") {
      const int channels = (encoding == "bgr8" || encoding == "rgb8") ? 3 : 4;
      const size_t min_step = static_cast<size_t>(width) * static_cast<size_t>(channels);
      const size_t required_size = step * static_cast<size_t>(height);
      if (step < min_step || msg->data.size() < required_size) {
        RCLCPP_ERROR(get_logger(), "invalid %s image buffer", msg->encoding.c_str());
        return false;
      }

      const int type = channels == 3 ? CV_8UC3 : CV_8UC4;
      cv::Mat color(height, width, type, const_cast<uint8_t *>(msg->data.data()), step);
      int code = cv::COLOR_BGR2GRAY;
      if (encoding == "rgb8") {
        code = cv::COLOR_RGB2GRAY;
      } else if (encoding == "bgra8") {
        code = cv::COLOR_BGRA2GRAY;
      } else if (encoding == "rgba8") {
        code = cv::COLOR_RGBA2GRAY;
      }
      cv::cvtColor(color, gray, code);
      return true;
    }

    RCLCPP_ERROR(get_logger(), "unsupported image encoding: %s", msg->encoding.c_str());
    return false;
  }

  DecodeResult decodeWithZBar(const cv::Mat &gray)
  {
    DecodeResult result;
#ifdef QR_APPROACH_HAS_ZBAR
    try {
      zbar::Image zbar_image(gray.cols, gray.rows, "Y800", gray.data, gray.cols * gray.rows);
      const int count = zbar_scanner_.scan(zbar_image);
      if (count <= 0) {
        return result;
      }

      for (zbar::Image::SymbolIterator symbol = zbar_image.symbol_begin();
        symbol != zbar_image.symbol_end();
        ++symbol)
      {
        result.text = symbol->get_data();
        result.decoded = !result.text.empty();

        const unsigned int location_size = symbol->get_location_size();
        if (location_size > 0U) {
          double sum_x = 0.0;
          double sum_y = 0.0;
          for (unsigned int i = 0; i < location_size; ++i) {
            sum_x += static_cast<double>(symbol->get_location_x(i));
            sum_y += static_cast<double>(symbol->get_location_y(i));
          }
          result.located = true;
          result.location.valid = true;
          result.location.center_x = sum_x / static_cast<double>(location_size);
          result.location.center_y = sum_y / static_cast<double>(location_size);
          result.location.image_width = gray.cols;
          result.location.image_height = gray.rows;
        }
        return result;
      }
    } catch (const std::exception &error) {
      RCLCPP_ERROR(get_logger(), "ZBar decode failed: %s", error.what());
    }
#else
    (void)gray;
#endif
    return result;
  }

  DecodeResult decodeWithWeChat(const cv::Mat &gray, double scale = -1.0)
  {
    DecodeResult result;
    if (!wechat_detector_) {
      return result;
    }

    const double active_scale = scale > 0.0 ? scale : wechat_scale_;
    cv::Mat decode_image;
    if (std::abs(active_scale - 1.0) > 1e-6) {
      const int resized_width = std::max(1, static_cast<int>(std::lround(gray.cols * active_scale)));
      const int resized_height = std::max(1, static_cast<int>(std::lround(gray.rows * active_scale)));
      cv::resize(
        gray,
        decode_image,
        cv::Size(resized_width, resized_height),
        0,
        0,
        active_scale < 1.0 ? cv::INTER_AREA : cv::INTER_LINEAR);
    } else {
      decode_image = gray;
    }

    try {
      std::vector<cv::Mat> points;
      const std::vector<cv::String> decoded_info =
        wechat_detector_->detectAndDecode(decode_image, points);

      for (std::size_t i = 0; i < points.size(); ++i) {
        QrLocation location = locationFromPoints(points[i], active_scale, gray.cols, gray.rows);
        if (location.valid && !result.located) {
          result.located = true;
          result.location = location;
        }

        if (i < decoded_info.size() && !decoded_info[i].empty()) {
          result.decoded = true;
          result.text = decoded_info[i];
          if (location.valid) {
            result.located = true;
            result.location = location;
          }
          return result;
        }
      }

      for (const auto &info : decoded_info) {
        if (!info.empty()) {
          result.decoded = true;
          result.text = info;
          return result;
        }
      }
    } catch (const cv::Exception &error) {
      RCLCPP_ERROR(get_logger(), "WeChatQRCode decode failed: %s", error.what());
    }

    return result;
  }

  QrLocation locationFromPoints(
    const cv::Mat &points,
    double scale,
    int image_width,
    int image_height) const
  {
    QrLocation location;
    if (points.empty()) {
      return location;
    }

    cv::Mat point_matrix;
    points.convertTo(point_matrix, CV_32F);

    std::vector<cv::Point2f> extracted;
    if (point_matrix.channels() == 2) {
      for (int r = 0; r < point_matrix.rows; ++r) {
        for (int c = 0; c < point_matrix.cols; ++c) {
          extracted.push_back(point_matrix.at<cv::Point2f>(r, c));
        }
      }
    } else if (point_matrix.cols >= 2) {
      for (int r = 0; r < point_matrix.rows; ++r) {
        extracted.emplace_back(point_matrix.at<float>(r, 0), point_matrix.at<float>(r, 1));
      }
    } else if (point_matrix.rows >= 2) {
      for (int c = 0; c < point_matrix.cols; ++c) {
        extracted.emplace_back(point_matrix.at<float>(0, c), point_matrix.at<float>(1, c));
      }
    }

    if (extracted.empty()) {
      return location;
    }

    double sum_x = 0.0;
    double sum_y = 0.0;
    const double safe_scale = scale > 1e-6 ? scale : 1.0;
    for (const auto &point : extracted) {
      sum_x += static_cast<double>(point.x) / safe_scale;
      sum_y += static_cast<double>(point.y) / safe_scale;
    }

    location.valid = true;
    location.center_x = sum_x / static_cast<double>(extracted.size());
    location.center_y = sum_y / static_cast<double>(extracted.size());
    location.image_width = image_width;
    location.image_height = image_height;
    return location;
  }

  void updateLocation(const QrLocation &location)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_location_ = location;
    has_location_ = location.valid;
  }

  void clearLocation()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    has_location_ = false;
  }

  void publishDecodedResult(const std::string &text)
  {
    if (text.empty()) {
      return;
    }

    bool first_decode = false;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      if (decoded_text_ != text) {
        first_decode = true;
      }
      decoded_text_ = text;
      if (stop_after_decode_) {
        decoded_.store(true);
      }
    }

    set_parameter(rclcpp::Parameter("last_qr_code_result", text));

    std_msgs::msg::String result_msg;
    result_msg.data = text;
    result_pub_->publish(result_msg);

    if (first_decode) {
      RCLCPP_INFO(get_logger(), "QR decoded successfully: %s", text.c_str());
    }

    cmd_vel_pub_->publish(oldsix_qr_make_stopped_twist());
  }

  void cmdTimerCallback()
  {
    QrLocation location;
    bool has_location = false;
    const bool decoded = decoded_.load();

    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      location = latest_location_;
      has_location = has_location_;
    }

    if (decoded) {
      cmd_vel_pub_->publish(oldsix_qr_make_stopped_twist());
      return;
    }

    if (!has_location || !location.valid || location.image_width <= 0) {
      if (stop_on_lost_) {
        cmd_vel_pub_->publish(oldsix_qr_make_stopped_twist());
      }
      return;
    }

    const double image_center_x = static_cast<double>(location.image_width) / 2.0;
    double error_px = image_center_x - location.center_x;
    if (std::abs(error_px) < static_cast<double>(deadband_px_)) {
      error_px = 0.0;
    }

    const double normalized_error = error_px / std::max(1.0, image_center_x);
    const double angular_z = std::clamp(
      angular_gain_ * normalized_error,
      -max_angular_z_,
      max_angular_z_);

    geometry_msgs::msg::Twist twist;
    twist.linear.x = linear_speed_;
    twist.angular.z = angular_z;
    cmd_vel_pub_->publish(twist);
  }

  std::string model_path_;
  std::string input_topic_{"/nv12"};
  std::string output_topic_{"/qr_code_result"};
  std::string cmd_vel_topic_{"/cmd_vel"};
  double process_interval_s_{0.05};
  double cmd_vel_publish_hz_{20.0};
  double linear_speed_{0.12};
  double angular_gain_{0.6};
  double max_angular_z_{0.5};
  int deadband_px_{30};
  bool stop_on_lost_{true};
  bool stop_after_decode_{true};
  double wechat_scale_{0.5};
  bool wechat_full_resolution_retry_{true};
  bool zbar_qrcode_only_{true};

  rclcpp::Time last_image_time_{0, 0, RCL_ROS_TIME};
  std::atomic<bool> decoded_{false};
  std::string decoded_text_;

  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  sensor_msgs::msg::Image::SharedPtr latest_frame_;
  bool has_new_frame_{false};
  bool stop_processing_{false};
  std::thread processing_thread_;

  std::mutex state_mutex_;
  QrLocation latest_location_;
  bool has_location_{false};

  cv::Ptr<cv::wechat_qrcode::WeChatQRCode> wechat_detector_;
#ifdef QR_APPROACH_HAS_ZBAR
  zbar::ImageScanner zbar_scanner_;
#endif

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
};

// multi_point_nav.cpp
/*
 * multi_point_nav
 *
 * 功能说明:
 * - 从 ROS2 参数/YAML 中读取多个导航目标点。
 * - 按顺序将目标点发送到 Nav2 的 NavigateToPose action，默认 /navigate_to_pose。
 * - 不直接发布 /cmd_vel，速度控制完全交给 Nav2。
 * - 发布当前多点导航状态到 /multi_point_nav/status，便于后续状态机判断进度。
 */

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

namespace
{
struct Waypoint
{
  std::string name;
  double x{0.0};
  double y{0.0};
  double qx{0.0};
  double qy{0.0};
  double qz{0.0};
  double qw{1.0};
};

geometry_msgs::msg::PoseStamped makePose(
  const Waypoint &waypoint,
  const std::string &frame_id,
  const rclcpp::Time &stamp)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = frame_id;
  pose.header.stamp = stamp;
  pose.pose.position.x = waypoint.x;
  pose.pose.position.y = waypoint.y;
  pose.pose.position.z = 0.0;

  pose.pose.orientation.x = waypoint.qx;
  pose.pose.orientation.y = waypoint.qy;
  pose.pose.orientation.z = waypoint.qz;
  pose.pose.orientation.w = waypoint.qw;
  return pose;
}
}  // namespace

class MultiPointNav : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit MultiPointNav(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("multi_point_nav", options)
  {
    loadParameters();

    const auto status_qos = rclcpp::QoS(10).reliable().transient_local();
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, status_qos);
    action_client_ = rclcpp_action::create_client<NavigateToPose>(this, action_name_);

    publishStatus("stopped");
    start_timer_ = create_wall_timer(200ms, [this]() {
      start_timer_->cancel();
      startNavigation();
    });

    RCLCPP_INFO(
      get_logger(),
      "multi_point_nav started, action=%s, waypoints=%zu",
      action_name_.c_str(),
      waypoints_.size());
  }

private:
  void loadParameters()
  {
    action_name_ = declare_parameter<std::string>("action_name", action_name_);
    status_topic_ = declare_parameter<std::string>("status_topic", status_topic_);
    frame_id_ = declare_parameter<std::string>("frame_id", frame_id_);
    stop_on_failure_ = declare_parameter<bool>("stop_on_failure", stop_on_failure_);
    loop_ = declare_parameter<bool>("loop", loop_);
    action_server_timeout_sec_ = std::max(
      0.0, declare_parameter<double>("action_server_timeout_sec", action_server_timeout_sec_));
    wait_between_goals_sec_ = std::max(
      0.0, declare_parameter<double>("wait_between_goals_sec", wait_between_goals_sec_));

    std::vector<std::string> names =
      declare_parameter<std::vector<std::string>>("waypoint_names", {"p1", "p2", "p3"});
    std::vector<double> xs =
      declare_parameter<std::vector<double>>("waypoint_x", {0.0, 1.0, 2.0});
    std::vector<double> ys =
      declare_parameter<std::vector<double>>("waypoint_y", {0.0, 1.0, 0.5});
    std::vector<double> qxs =
      declare_parameter<std::vector<double>>("waypoint_qx", {0.0, 0.0, 0.0});
    std::vector<double> qys =
      declare_parameter<std::vector<double>>("waypoint_qy", {0.0, 0.0, 0.0});
    std::vector<double> qzs =
      declare_parameter<std::vector<double>>("waypoint_qz", {0.0, 0.0, 0.7068});
    std::vector<double> qws =
      declare_parameter<std::vector<double>>("waypoint_qw", {1.0, 1.0, 0.7074});

    if (xs.empty() || ys.empty() || qxs.empty() || qys.empty() || qzs.empty() || qws.empty()) {
      RCLCPP_ERROR(get_logger(), "Waypoint arrays cannot be empty");
      return;
    }
    if (
      xs.size() != ys.size() || xs.size() != qxs.size() || xs.size() != qys.size() ||
      xs.size() != qzs.size() || xs.size() != qws.size())
    {
      RCLCPP_ERROR(
        get_logger(),
        "Waypoint array sizes must match: x=%zu y=%zu qx=%zu qy=%zu qz=%zu qw=%zu",
        xs.size(),
        ys.size(),
        qxs.size(),
        qys.size(),
        qzs.size(),
        qws.size());
      return;
    }

    if (names.size() != xs.size()) {
      RCLCPP_WARN(
        get_logger(),
        "waypoint_names size does not match waypoint count; generating default names");
      names.clear();
      for (std::size_t i = 0; i < xs.size(); ++i) {
        names.push_back("p" + std::to_string(i + 1));
      }
    }

    waypoints_.clear();
    waypoints_.reserve(xs.size());
    for (std::size_t i = 0; i < xs.size(); ++i) {
      Waypoint waypoint;
      waypoint.name = names[i];
      waypoint.x = xs[i];
      waypoint.y = ys[i];
      waypoint.qx = qxs[i];
      waypoint.qy = qys[i];
      waypoint.qz = qzs[i];
      waypoint.qw = qws[i];
      waypoints_.push_back(waypoint);
    }
  }

  void startNavigation()
  {
    if (waypoints_.empty()) {
      publishStatus("stopped");
      RCLCPP_ERROR(get_logger(), "No valid waypoints loaded");
      return;
    }

    publishStatus("waiting_server");
    const auto timeout = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(action_server_timeout_sec_));
    if (!action_client_->wait_for_action_server(timeout)) {
      publishStatus("stopped");
      RCLCPP_ERROR(
        get_logger(),
        "NavigateToPose action server %s is not available",
        action_name_.c_str());
      return;
    }

    current_index_ = 0;
    sendCurrentGoal();
  }

  void sendCurrentGoal()
  {
    if (current_index_ >= waypoints_.size()) {
      if (loop_) {
        current_index_ = 0;
      } else {
        publishStatus("all_succeeded");
        RCLCPP_INFO(get_logger(), "All waypoints succeeded");
        return;
      }
    }

    const auto index = current_index_;
    const auto waypoint = waypoints_[index];

    NavigateToPose::Goal goal;
    goal.pose = makePose(waypoint, frame_id_, now());

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback = [this, index, waypoint](
      GoalHandleNavigateToPose::SharedPtr goal_handle) {
        onGoalResponse(index, waypoint, goal_handle);
      };
    options.result_callback = [this, index, waypoint](
      const GoalHandleNavigateToPose::WrappedResult &result) {
        onResult(index, waypoint, result);
      };

    publishStatus("running:" + waypoint.name);
    RCLCPP_INFO(
      get_logger(),
      "Sending waypoint %zu/%zu %s: x=%.3f y=%.3f q=(%.4f, %.4f, %.4f, %.4f)",
      index + 1,
      waypoints_.size(),
      waypoint.name.c_str(),
      waypoint.x,
      waypoint.y,
      waypoint.qx,
      waypoint.qy,
      waypoint.qz,
      waypoint.qw);
    action_client_->async_send_goal(goal, options);
  }

  void onGoalResponse(
    std::size_t index,
    const Waypoint &waypoint,
    const GoalHandleNavigateToPose::SharedPtr goal_handle)
  {
    if (index != current_index_) {
      return;
    }
    if (!goal_handle) {
      publishStatus("failed:" + waypoint.name);
      RCLCPP_WARN(get_logger(), "Waypoint %s was rejected", waypoint.name.c_str());
      handleFailure();
      return;
    }

    active_goal_handle_ = goal_handle;
  }

  void onResult(
    std::size_t index,
    const Waypoint &waypoint,
    const GoalHandleNavigateToPose::WrappedResult &result)
  {
    if (index != current_index_) {
      return;
    }

    active_goal_handle_.reset();
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      publishStatus("succeeded:" + waypoint.name);
      RCLCPP_INFO(get_logger(), "Waypoint %s succeeded", waypoint.name.c_str());
      ++current_index_;
      scheduleNextGoal();
      return;
    }

    publishStatus("failed:" + waypoint.name);
    RCLCPP_WARN(get_logger(), "Waypoint %s failed or was canceled", waypoint.name.c_str());
    handleFailure();
  }

  void handleFailure()
  {
    if (stop_on_failure_) {
      publishStatus("stopped");
      return;
    }
    ++current_index_;
    scheduleNextGoal();
  }

  void scheduleNextGoal()
  {
    if (wait_between_goals_sec_ <= 0.0) {
      sendCurrentGoal();
      return;
    }

    const auto delay = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(wait_between_goals_sec_));
    next_goal_timer_ = create_wall_timer(delay, [this]() {
      next_goal_timer_->cancel();
      sendCurrentGoal();
    });
  }

  void publishStatus(const std::string &status)
  {
    if (status == last_status_) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = status;
    status_pub_->publish(msg);
    last_status_ = status;
  }

  std::string action_name_{"/navigate_to_pose"};
  std::string status_topic_{"/multi_point_nav/status"};
  std::string frame_id_{"map"};
  bool stop_on_failure_{true};
  bool loop_{false};
  double action_server_timeout_sec_{5.0};
  double wait_between_goals_sec_{0.2};

  std::vector<Waypoint> waypoints_;
  std::size_t current_index_{0};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
  GoalHandleNavigateToPose::SharedPtr active_goal_handle_;
  rclcpp::TimerBase::SharedPtr start_timer_;
  rclcpp::TimerBase::SharedPtr next_goal_timer_;
  std::string last_status_;
};

// yellow_channel.cpp
/*
 * 功能说明:
 * - 订阅相机图像话题，默认 /nv12，支持 BGR/RGB/Mono/NV12 输入。
 * - 在 ROI 内进行 HSV 与 Lab 阈值分割，融合得到最终 mask，再提取通道边线和中线。
 * - 使用中线目标点进行 PID 巡线控制，发布 geometry_msgs/Twist 到 /cmd_vel。
 * - 只发布轻量调试图像: track_mask 与 dashboard，不发布 raw/crop/hsv/lab/final/result 等中间图像话题。
 * - 通过 ROS2 参数服务器读取 course.direction 等参数，在启动前期给中线加入一次入口偏置:
 *   cw 表示顺时针，目标中线左偏；ccw 表示逆时针，目标中线右偏。
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "cv_bridge/cv_bridge.h"
#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/header.hpp"

#include <opencv2/opencv.hpp>

using namespace std::chrono_literals;

namespace
{
constexpr int kAndFusion = 0;
constexpr int kOrFusion = 1;

struct TrackConfig
{
  bool dark_region{true};
  int dark_threshold{128};
  double min_area{2621.0};
  int min_width_px{30};
  int min_height_px{20};
  int line_thickness_px{2};
};

struct CenterlineConfig
{
  int row_step_px{4};
  int min_row_width_px{30};
  int smooth_window{7};
  int thickness_px{3};
  bool cross_guard_enabled{true};
  int cross_min_rows{1};
  bool hold_last_cmd_on_cross{true};
};

struct PidConfig
{
  bool enabled{true};
  double linear_speed{0.22};
  double min_linear_speed{0.12};
  double angular_gain{0.9};
  double max_angular_z{0.8};
  int lookahead_y_px{-1};
  int lookahead_from_bottom_px{120};
  int deadband_px{8};
  double kp{0.8};
  double ki{0.0};
  double kd{0.7};
  double integral_limit{1.0};
  int min_centerline_points{5};
  bool stop_on_lost{true};
  double cmd_vel_publish_hz{30.0};
  std::string cmd_vel_topic{"/cmd_vel"};
};

struct DebugConfig
{
  bool publish_images{true};
  bool publish_dashboard{true};
  double print_interval_sec{0.5};
};

struct CourseConfig
{
  std::string direction{"cw"};
  int entry_bias_offset_px{10};
  double entry_bias_duration_sec{1.5};
  bool entry_bias_enabled{true};
};

struct RedTextTriggerConfig
{
  bool enabled{true};
  double start_delay_sec{3.0};
  double roi_width_ratio{0.35};
  double roi_height_ratio{0.35};
  int h1_min{0};
  int h1_max{10};
  int h2_min{160};
  int h2_max{179};
  int s_min{80};
  int s_max{255};
  int v_min{80};
  int v_max{255};
  int open_kernel{3};
  int close_kernel{5};
  int dilate_kernel{3};
  int min_red_pixels{80};
  double min_red_area_px{50.0};
  bool single_shot{true};
};

struct RedTurnConfig
{
  bool enabled{true};
  double linear_speed{0.2};
  double angular_z_abs{0.6};
  double hold_sec{1.0};
};

struct RedTextDebug
{
  bool detection_allowed{false};
  bool detected{false};
  bool turn_triggered{false};
  bool turn_active{false};
  bool turn_consumed{false};
  cv::Rect roi;
  std::string direction{"cw"};
  int red_pixels{0};
  double largest_area_px{0.0};
  double turn_remaining_sec{0.0};
};

struct PidState
{
  double last_error{0.0};
  double error_sum{0.0};
  std::chrono::steady_clock::time_point last_time{};
  bool initialized{false};
};

struct PidDebug
{
  bool valid{false};
  bool stopped{true};
  int centerline_points{0};
  int target_x{-1};
  int target_y{-1};
  int error_px{0};
  double pid_error{0.0};
  double pid_p{0.0};
  double pid_i{0.0};
  double pid_d{0.0};
  double pid_output{0.0};
  double angular_z{0.0};
  double linear_x{0.0};
  std::string mode{"LOST"};
};

struct LineTrackResult
{
  std::vector<int> left_boundary;
  std::vector<int> right_boundary;
  std::vector<int> center_line;
  int target_center_x{0};
  int error{0};
  int valid_rows{0};
  int crossed_rows{0};
  bool crossed{false};
  bool lost{true};
};

int makeOddKernelSize(int size)
{
  size = std::max(size, 1);
  if (size % 2 == 0) {
    ++size;
  }
  return size;
}

int makeMedianKernelSize(int size)
{
  return std::max(3, std::min(makeOddKernelSize(size), 7));
}

void drawLabel(cv::Mat &image, const std::string &text, const cv::Point &origin)
{
  cv::putText(image, text, origin, cv::FONT_HERSHEY_SIMPLEX, 0.58, cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
  cv::putText(image, text, origin, cv::FONT_HERSHEY_SIMPLEX, 0.58, cv::Scalar(255, 255, 255), 1, cv::LINE_AA);
}

geometry_msgs::msg::Twist oldsix_yellow_make_stopped_twist()
{
  geometry_msgs::msg::Twist twist;
  twist.linear.x = 0.0;
  twist.angular.z = 0.0;
  return twist;
}
}  // namespace

class SingleCetnerlineParam : public rclcpp::Node
{
public:
  explicit SingleCetnerlineParam(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("single_cetnerline_param_node", options)
  {
    loadParameters();
    entry_bias_start_time_ = std::chrono::steady_clock::now();
    setupParameterCallback();
    createPublishers();
    createImageSubscription();

    const CourseConfig course_config = readCourseConfigFromParameterServer();
    RCLCPP_INFO(
      get_logger(),
      "single cetnerline param started: image_topic=%s crop=(%d,%d,%d,%d) cmd_vel=%s",
      image_topic_.c_str(),
      crop_x_,
      crop_y_,
      crop_width_,
      crop_height_,
      pid_config_.cmd_vel_topic.c_str());
    RCLCPP_INFO(
      get_logger(),
      "entry bias: enabled=%s direction=%s offset=%dpx duration=%.2fs",
      course_config.entry_bias_enabled ? "true" : "false",
      course_config.direction.c_str(),
      course_config.entry_bias_offset_px,
      course_config.entry_bias_duration_sec);
    RCLCPP_INFO(
      get_logger(),
      "red text trigger: enabled=%s delay=%.2fs roi=(%.2f,%.2f) turn=%s v=%.2f wz=%.2f hold=%.2fs",
      red_text_config_.enabled ? "true" : "false",
      red_text_config_.start_delay_sec,
      red_text_config_.roi_width_ratio,
      red_text_config_.roi_height_ratio,
      red_turn_config_.enabled ? "true" : "false",
      red_turn_config_.linear_speed,
      red_turn_config_.angular_z_abs,
      red_turn_config_.hold_sec);
  }

private:
  int declareIntParameter(const std::string &name, int default_value)
  {
    const int64_t value = declare_parameter<int64_t>(name, static_cast<int64_t>(default_value));
    if (value > static_cast<int64_t>(std::numeric_limits<int>::max())) {
      return std::numeric_limits<int>::max();
    }
    if (value < static_cast<int64_t>(std::numeric_limits<int>::min())) {
      return std::numeric_limits<int>::min();
    }
    return static_cast<int>(value);
  }

  void loadParameters()
  {
    image_topic_ = declare_parameter<std::string>("image_topic", image_topic_);
    frame_id_ = declare_parameter<std::string>("frame_id", frame_id_);

    crop_x_ = declareIntParameter("crop_x", crop_x_);
    crop_y_ = declareIntParameter("crop_y", crop_y_);
    crop_width_ = declareIntParameter("crop_width", crop_width_);
    crop_height_ = declareIntParameter("crop_height", crop_height_);

    h_min_ = declareIntParameter("h_min", h_min_);
    h_max_ = declareIntParameter("h_max", h_max_);
    s_min_ = declareIntParameter("s_min", s_min_);
    s_max_ = declareIntParameter("s_max", s_max_);
    v_min_ = declareIntParameter("v_min", v_min_);
    v_max_ = declareIntParameter("v_max", v_max_);
    l_min_ = declareIntParameter("l_min", l_min_);
    l_max_ = declareIntParameter("l_max", l_max_);
    a_min_ = declareIntParameter("a_min", a_min_);
    a_max_ = declareIntParameter("a_max", a_max_);
    b_min_ = declareIntParameter("b_min", b_min_);
    b_max_ = declareIntParameter("b_max", b_max_);
    kernel_size_ = declareIntParameter("kernel_size", kernel_size_);
    min_area_ = declareIntParameter("min_area", min_area_);
    dilate_iterations_ = declareIntParameter("dilate_iterations", dilate_iterations_);
    keep_largest_ = declareIntParameter("keep_largest", keep_largest_);
    fusion_mode_ = declareIntParameter("fusion_mode", fusion_mode_);

    track_config_.dark_region = declare_parameter<bool>("track.dark_region", track_config_.dark_region);
    track_config_.dark_threshold = std::clamp(
      declareIntParameter("track.dark_threshold", track_config_.dark_threshold), 0, 255);
    track_config_.min_area = std::max(
      0.0, declare_parameter<double>("track.min_area", track_config_.min_area));
    track_config_.min_width_px = std::max(
      1, declareIntParameter("track.min_width_px", track_config_.min_width_px));
    track_config_.min_height_px = std::max(
      1, declareIntParameter("track.min_height_px", track_config_.min_height_px));
    track_config_.line_thickness_px = std::max(
      1, declareIntParameter("track.line_thickness_px", track_config_.line_thickness_px));

    centerline_config_.row_step_px = std::max(
      1, declareIntParameter("centerline.row_step_px", centerline_config_.row_step_px));
    centerline_config_.min_row_width_px = std::max(
      1, declareIntParameter("centerline.min_row_width_px", centerline_config_.min_row_width_px));
    centerline_config_.smooth_window = std::max(
      1, declareIntParameter("centerline.smooth_window", centerline_config_.smooth_window));
    centerline_config_.thickness_px = std::max(
      1, declareIntParameter("centerline.thickness_px", centerline_config_.thickness_px));
    centerline_config_.cross_guard_enabled =
      declare_parameter<bool>("centerline.cross_guard_enabled", centerline_config_.cross_guard_enabled);
    centerline_config_.cross_min_rows = std::max(
      1, declareIntParameter("centerline.cross_min_rows", centerline_config_.cross_min_rows));
    centerline_config_.hold_last_cmd_on_cross =
      declare_parameter<bool>("centerline.hold_last_cmd_on_cross", centerline_config_.hold_last_cmd_on_cross);

    pid_config_.enabled = declare_parameter<bool>("pid.enabled", pid_config_.enabled);
    pid_config_.linear_speed = std::max(
      0.0, declare_parameter<double>("pid.linear_speed", pid_config_.linear_speed));
    pid_config_.min_linear_speed = std::clamp(
      declare_parameter<double>("pid.min_linear_speed", pid_config_.min_linear_speed),
      0.0,
      pid_config_.linear_speed);
    pid_config_.angular_gain = std::max(
      0.0, declare_parameter<double>("pid.angular_gain", pid_config_.angular_gain));
    pid_config_.max_angular_z = std::max(
      0.0, declare_parameter<double>("pid.max_angular_z", pid_config_.max_angular_z));
    pid_config_.lookahead_y_px = declareIntParameter("pid.lookahead_y_px", pid_config_.lookahead_y_px);
    pid_config_.lookahead_from_bottom_px = std::max(
      0, declareIntParameter("pid.lookahead_from_bottom_px", pid_config_.lookahead_from_bottom_px));
    pid_config_.deadband_px = std::max(
      0, declareIntParameter("pid.deadband_px", pid_config_.deadband_px));
    pid_config_.kp = std::max(0.0, declare_parameter<double>("pid.kp", pid_config_.kp));
    pid_config_.ki = std::max(0.0, declare_parameter<double>("pid.ki", pid_config_.ki));
    pid_config_.kd = std::max(0.0, declare_parameter<double>("pid.kd", pid_config_.kd));
    pid_config_.integral_limit = std::max(
      0.0, declare_parameter<double>("pid.integral_limit", pid_config_.integral_limit));
    pid_config_.min_centerline_points = std::max(
      1, declareIntParameter("pid.min_centerline_points", pid_config_.min_centerline_points));
    pid_config_.stop_on_lost = declare_parameter<bool>("pid.stop_on_lost", pid_config_.stop_on_lost);
    pid_config_.cmd_vel_publish_hz = std::max(
      0.0, declare_parameter<double>("pid.cmd_vel_publish_hz", pid_config_.cmd_vel_publish_hz));
    pid_config_.cmd_vel_topic = declare_parameter<std::string>("pid.cmd_vel_topic", pid_config_.cmd_vel_topic);

    debug_config_.publish_images = declare_parameter<bool>("debug.publish_images", debug_config_.publish_images);
    debug_config_.publish_dashboard = declare_parameter<bool>("debug.publish_dashboard", debug_config_.publish_dashboard);
    debug_config_.print_interval_sec = std::max(
      0.0, declare_parameter<double>("debug.print_interval_sec", debug_config_.print_interval_sec));

    course_config_.direction =
      declare_parameter<std::string>("course.direction", course_config_.direction);
    if (!isValidCourseDirection(course_config_.direction)) {
      RCLCPP_WARN(
        get_logger(),
        "course.direction only supports cw/ccw, got '%s'; using cw",
        course_config_.direction.c_str());
      course_config_.direction = "cw";
    }
    course_config_.entry_bias_offset_px = std::max(
      0, declareIntParameter("course.entry_bias_offset_px", course_config_.entry_bias_offset_px));
    course_config_.entry_bias_duration_sec = std::max(
      0.0,
      declare_parameter<double>(
        "course.entry_bias_duration_sec", course_config_.entry_bias_duration_sec));
    course_config_.entry_bias_enabled =
      declare_parameter<bool>("course.entry_bias_enabled", course_config_.entry_bias_enabled);

    red_text_config_.enabled =
      declare_parameter<bool>("red_text_trigger.enabled", red_text_config_.enabled);
    red_text_config_.start_delay_sec = std::max(
      0.0, declare_parameter<double>("red_text_trigger.start_delay_sec", red_text_config_.start_delay_sec));
    red_text_config_.roi_width_ratio = std::clamp(
      declare_parameter<double>("red_text_trigger.roi_width_ratio", red_text_config_.roi_width_ratio),
      0.0,
      1.0);
    red_text_config_.roi_height_ratio = std::clamp(
      declare_parameter<double>("red_text_trigger.roi_height_ratio", red_text_config_.roi_height_ratio),
      0.0,
      1.0);
    red_text_config_.h1_min = std::clamp(
      declareIntParameter("red_text_trigger.h1_min", red_text_config_.h1_min), 0, 179);
    red_text_config_.h1_max = std::clamp(
      declareIntParameter("red_text_trigger.h1_max", red_text_config_.h1_max), 0, 179);
    red_text_config_.h2_min = std::clamp(
      declareIntParameter("red_text_trigger.h2_min", red_text_config_.h2_min), 0, 179);
    red_text_config_.h2_max = std::clamp(
      declareIntParameter("red_text_trigger.h2_max", red_text_config_.h2_max), 0, 179);
    red_text_config_.s_min = std::clamp(
      declareIntParameter("red_text_trigger.s_min", red_text_config_.s_min), 0, 255);
    red_text_config_.s_max = std::clamp(
      declareIntParameter("red_text_trigger.s_max", red_text_config_.s_max), 0, 255);
    red_text_config_.v_min = std::clamp(
      declareIntParameter("red_text_trigger.v_min", red_text_config_.v_min), 0, 255);
    red_text_config_.v_max = std::clamp(
      declareIntParameter("red_text_trigger.v_max", red_text_config_.v_max), 0, 255);
    red_text_config_.open_kernel = std::max(
      0, declareIntParameter("red_text_trigger.open_kernel", red_text_config_.open_kernel));
    red_text_config_.close_kernel = std::max(
      0, declareIntParameter("red_text_trigger.close_kernel", red_text_config_.close_kernel));
    red_text_config_.dilate_kernel = std::max(
      0, declareIntParameter("red_text_trigger.dilate_kernel", red_text_config_.dilate_kernel));
    red_text_config_.min_red_pixels = std::max(
      1, declareIntParameter("red_text_trigger.min_red_pixels", red_text_config_.min_red_pixels));
    red_text_config_.min_red_area_px = std::max(
      0.0, declare_parameter<double>("red_text_trigger.min_red_area_px", red_text_config_.min_red_area_px));
    red_text_config_.single_shot =
      declare_parameter<bool>("red_text_trigger.single_shot", red_text_config_.single_shot);
    red_text_trigger_last_trigger_ =
      declare_parameter<std::string>("red_text_trigger.last_trigger", red_text_trigger_last_trigger_);

    red_turn_config_.enabled =
      declare_parameter<bool>("red_turn.enabled", red_turn_config_.enabled);
    red_turn_config_.linear_speed = std::max(
      0.0, declare_parameter<double>("red_turn.linear_speed", red_turn_config_.linear_speed));
    red_turn_config_.angular_z_abs = std::max(
      0.0, declare_parameter<double>("red_turn.angular_z_abs", red_turn_config_.angular_z_abs));
    red_turn_config_.hold_sec = std::max(
      0.0, declare_parameter<double>("red_turn.hold_sec", red_turn_config_.hold_sec));
  }

  bool isValidCourseDirection(const std::string &direction) const
  {
    return direction == "cw" || direction == "ccw";
  }

  CourseConfig readCourseConfigFromParameterServer() const
  {
    CourseConfig config = course_config_;
    rclcpp::Parameter parameter;

    if (
      get_parameter("course.direction", parameter) &&
      parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING)
    {
      const std::string direction = parameter.as_string();
      config.direction = isValidCourseDirection(direction) ? direction : "cw";
    }

    if (
      get_parameter("course.entry_bias_offset_px", parameter) &&
      parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER)
    {
      const int64_t value = parameter.as_int();
      config.entry_bias_offset_px = static_cast<int>(
        std::clamp<int64_t>(value, 0, static_cast<int64_t>(std::numeric_limits<int>::max())));
    }

    if (get_parameter("course.entry_bias_duration_sec", parameter)) {
      if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
        config.entry_bias_duration_sec = std::max(0.0, parameter.as_double());
      } else if (parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
        config.entry_bias_duration_sec = std::max(0.0, static_cast<double>(parameter.as_int()));
      }
    }

    if (
      get_parameter("course.entry_bias_enabled", parameter) &&
      parameter.get_type() == rclcpp::ParameterType::PARAMETER_BOOL)
    {
      config.entry_bias_enabled = parameter.as_bool();
    }

    return config;
  }

  void setupParameterCallback()
  {
    parameter_callback_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> &parameters) {
        return onParameterUpdate(parameters);
      });
  }

  rcl_interfaces::msg::SetParametersResult onParameterUpdate(
    const std::vector<rclcpp::Parameter> &parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto &parameter : parameters) {
      const std::string &name = parameter.get_name();
      if (name == "course.direction") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
          result.successful = false;
          result.reason = "course.direction must be a string";
          return result;
        }
        const std::string direction = parameter.as_string();
        if (!isValidCourseDirection(direction)) {
          result.successful = false;
          result.reason = "course.direction only supports cw or ccw";
          return result;
        }
      } else if (name == "course.entry_bias_offset_px") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER) {
          result.successful = false;
          result.reason = "course.entry_bias_offset_px must be an integer";
          return result;
        }
        if (parameter.as_int() < 0) {
          result.successful = false;
          result.reason = "course.entry_bias_offset_px must be >= 0";
          return result;
        }
      } else if (name == "course.entry_bias_duration_sec") {
        if (
          parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE &&
          parameter.get_type() != rclcpp::ParameterType::PARAMETER_INTEGER)
        {
          result.successful = false;
          result.reason = "course.entry_bias_duration_sec must be numeric";
          return result;
        }
        const double duration = parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ?
          parameter.as_double() : static_cast<double>(parameter.as_int());
        if (duration < 0.0) {
          result.successful = false;
          result.reason = "course.entry_bias_duration_sec must be >= 0";
          return result;
        }
      } else if (name == "course.entry_bias_enabled") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
          result.successful = false;
          result.reason = "course.entry_bias_enabled must be a bool";
          return result;
        }
      } else if (name == "red_text_trigger.last_trigger") {
        if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
          result.successful = false;
          result.reason = "red_text_trigger.last_trigger must be a string";
          return result;
        }
      }
    }

    bool reset_entry_bias_timer = false;
    for (const auto &parameter : parameters) {
      const std::string &name = parameter.get_name();
      if (name == "course.direction") {
        course_config_.direction = parameter.as_string();
      } else if (name == "course.entry_bias_offset_px") {
        course_config_.entry_bias_offset_px = static_cast<int>(parameter.as_int());
      } else if (name == "course.entry_bias_duration_sec") {
        course_config_.entry_bias_duration_sec =
          parameter.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ?
          parameter.as_double() : static_cast<double>(parameter.as_int());
      } else if (name == "course.entry_bias_enabled") {
        const bool previous = course_config_.entry_bias_enabled;
        course_config_.entry_bias_enabled = parameter.as_bool();
        if (!previous && course_config_.entry_bias_enabled) {
          reset_entry_bias_timer = true;
        }
      } else if (name == "red_text_trigger.last_trigger") {
        red_text_trigger_last_trigger_ = parameter.as_string();
      }
    }

    if (reset_entry_bias_timer) {
      entry_bias_start_time_ = std::chrono::steady_clock::now();
      RCLCPP_INFO(get_logger(), "entry bias re-enabled; timer reset");
    }

    return result;
  }

  void markRedTextTriggered()
  {
    red_text_trigger_last_trigger_ = "triggered";
    try {
      set_parameter(rclcpp::Parameter("red_text_trigger.last_trigger", red_text_trigger_last_trigger_));
    } catch (const std::exception &error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        1000,
        "failed to update red_text_trigger.last_trigger: %s",
        error.what());
    }
  }

  void createPublishers()
  {
    track_mask_pub_ = create_publisher<sensor_msgs::msg::Image>("/single_cetnerline_param/track_mask", 10);
    dashboard_pub_ = create_publisher<sensor_msgs::msg::Image>("/single_cetnerline_param/dashboard", 10);
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(pid_config_.cmd_vel_topic, 10);
  }

  void createImageSubscription()
  {
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&SingleCetnerlineParam::imageCallback, this, std::placeholders::_1));
  }

  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    cv::Mat full_bgr;
    try {
      full_bgr = convertImageToBgr(msg);
    } catch (const std::exception &error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "image conversion failed: %s", error.what());
      return;
    }

    if (full_bgr.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "empty /nv12 image");
      publishDriveCommand(oldsix_yellow_make_stopped_twist(), PidDebug{});
      return;
    }
    processBgrFrame(full_bgr, msg->header);
  }

  cv::Mat convertImageToBgr(const sensor_msgs::msg::Image::ConstSharedPtr &msg) const
  {
    const std::string encoding = msg->encoding;
    if (encoding == sensor_msgs::image_encodings::BGR8 || encoding == "bgr8") {
      return cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image.clone();
    }

    if (encoding == sensor_msgs::image_encodings::RGB8 || encoding == "rgb8") {
      cv::Mat rgb = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::RGB8)->image;
      cv::Mat bgr;
      cv::cvtColor(rgb, bgr, cv::COLOR_RGB2BGR);
      return bgr;
    }

    if (
      encoding == sensor_msgs::image_encodings::MONO8 ||
      encoding == sensor_msgs::image_encodings::TYPE_8UC1 ||
      encoding == "mono8" ||
      encoding == "8UC1")
    {
      cv::Mat gray = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8)->image;
      cv::Mat bgr;
      cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
      return bgr;
    }

    if (encoding == "nv12" || encoding == "yuv420_nv12") {
      if (msg->width == 0 || msg->height == 0 || msg->step < msg->width) {
        throw std::runtime_error("invalid NV12 image size or step");
      }

      const int nv12_rows = static_cast<int>(msg->height + msg->height / 2);
      const size_t required_size =
        static_cast<size_t>(msg->step) * static_cast<size_t>(nv12_rows);
      if (msg->data.size() < required_size) {
        throw std::runtime_error("NV12 image data is shorter than expected");
      }

      cv::Mat nv12(
        nv12_rows,
        static_cast<int>(msg->width),
        CV_8UC1,
        const_cast<uint8_t *>(msg->data.data()),
        msg->step);
      cv::Mat bgr;
      cv::cvtColor(nv12, bgr, cv::COLOR_YUV2BGR_NV12);
      return bgr;
    }

    return cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image.clone();
  }

  void processBgrFrame(const cv::Mat &full_bgr, const std_msgs::msg::Header &input_header)
  {
    const cv::Rect crop_rect = makeCropRect(full_bgr);
    const cv::Mat crop_bgr = full_bgr(crop_rect).clone();

    cv::Mat hsv_mask;
    cv::Mat lab_inv_mask;
    cv::Mat final_mask;
    processColorMasks(crop_bgr, hsv_mask, lab_inv_mask, final_mask);

    const cv::Mat track_mask = makeTrackMask(final_mask);
    const LineTrackResult line = trackCenterline(track_mask);
    const bool centerline_invalid = isCenterlineInvalid(line);
    std::vector<cv::Point> centerline =
      centerline_invalid ? std::vector<cv::Point>() : smoothCenterline(pointsFromLine(line.center_line));
    centerline = applyEntryBiasIfActive(centerline, track_mask.size());

    cv::Mat result = crop_bgr.clone();
    drawTrackedBoundary(result, line);
    drawCenterline(result, centerline, cv::Scalar(255, 0, 0));

    PidDebug debug;
    geometry_msgs::msg::Twist cmd;
    if (centerline_invalid) {
      cmd = makeCrossInvalidCommand(&debug, line);
    } else {
      cmd = makePidCommand(track_mask, centerline, &debug);
      rememberLastValidCommand(cmd, debug);
    }

    RedTextDebug red_debug;
    cmd = applyRedTextTrigger(crop_bgr, cmd, &debug, &red_debug);

    drawRedTextDebug(result, red_debug);
    drawPidDebug(result, debug);
    publishDriveCommand(cmd, debug);

    if (debug_config_.publish_images) {
      const cv::Mat dashboard = debug_config_.publish_dashboard ? makeDashboard(full_bgr, result) : cv::Mat();
      publishImages(input_header, track_mask, dashboard);
    }
    printDebugThrottled(crop_rect, debug, line, red_debug);
  }

  cv::Rect makeCropRect(const cv::Mat &frame) const
  {
    const int max_x = std::max(frame.cols - 1, 0);
    const int max_y = std::max(frame.rows - 1, 0);
    const int x = std::max(0, std::min(crop_x_, max_x));
    const int y = std::max(0, std::min(crop_y_, max_y));
    const int width = std::max(1, std::min(crop_width_, frame.cols - x));
    const int height = std::max(1, std::min(crop_height_, frame.rows - y));
    return cv::Rect(x, y, width, height);
  }

  void processColorMasks(
    const cv::Mat &frame,
    cv::Mat &hsv_mask,
    cv::Mat &lab_inv_mask,
    cv::Mat &final_mask)
  {
    cv::Mat filtered;
    cv::bilateralFilter(frame, filtered, 5, 50, 50);

    cv::Mat hsv;
    cv::cvtColor(filtered, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(
      hsv,
      cv::Scalar(std::min(h_min_, h_max_), std::min(s_min_, s_max_), std::min(v_min_, v_max_)),
      cv::Scalar(std::max(h_min_, h_max_), std::max(s_min_, s_max_), std::max(v_min_, v_max_)),
      hsv_mask);
    denoiseMask(hsv_mask, false);

    cv::Mat lab;
    cv::cvtColor(filtered, lab, cv::COLOR_BGR2Lab);
    cv::inRange(
      lab,
      cv::Scalar(std::min(l_min_, l_max_), std::min(a_min_, a_max_), std::min(b_min_, b_max_)),
      cv::Scalar(std::max(l_min_, l_max_), std::max(a_min_, a_max_), std::max(b_min_, b_max_)),
      lab_inv_mask);
    denoiseMask(lab_inv_mask, false);
    cv::bitwise_not(lab_inv_mask, lab_inv_mask);
    denoiseMask(lab_inv_mask, false);

    if (fusion_mode_ == kAndFusion) {
      cv::bitwise_and(hsv_mask, lab_inv_mask, final_mask);
    } else {
      cv::bitwise_or(hsv_mask, lab_inv_mask, final_mask);
    }
    denoiseMask(final_mask, true);
  }

  void denoiseMask(cv::Mat &mask, bool final_stage)
  {
    const int kernel_size = makeOddKernelSize(kernel_size_);
    const cv::Mat kernel =
      cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kernel_size, kernel_size));

    cv::medianBlur(mask, mask, makeMedianKernelSize(kernel_size));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

    if (final_stage && dilate_iterations_ > 0) {
      cv::dilate(mask, mask, kernel, cv::Point(-1, -1), dilate_iterations_);
      cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    }

    filterMaskComponents(mask, min_area_, final_stage && keep_largest_ != 0);
  }

  void filterMaskComponents(cv::Mat &mask, int min_area, bool keep_largest) const
  {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    cv::Mat cleaned = cv::Mat::zeros(mask.size(), CV_8UC1);
    int best_index = -1;
    double best_area = 0.0;

    for (std::size_t i = 0; i < contours.size(); ++i) {
      const double area = cv::contourArea(contours[i]);
      if (area < static_cast<double>(std::max(0, min_area))) {
        continue;
      }
      if (keep_largest) {
        if (area > best_area) {
          best_area = area;
          best_index = static_cast<int>(i);
        }
      } else {
        cv::drawContours(cleaned, contours, static_cast<int>(i), cv::Scalar(255), cv::FILLED);
      }
    }

    if (keep_largest && best_index >= 0) {
      cv::drawContours(cleaned, contours, best_index, cv::Scalar(255), cv::FILLED);
    }
    mask = cleaned;
  }

  cv::Mat makeTrackMask(const cv::Mat &final_mask) const
  {
    cv::Mat track_mask;
    cv::threshold(
      final_mask,
      track_mask,
      track_config_.dark_threshold,
      255,
      track_config_.dark_region ? cv::THRESH_BINARY_INV : cv::THRESH_BINARY);

    const int kernel_size = makeOddKernelSize(kernel_size_);
    const cv::Mat kernel =
      cv::getStructuringElement(cv::MORPH_RECT, cv::Size(kernel_size, kernel_size));
    cv::medianBlur(track_mask, track_mask, makeMedianKernelSize(kernel_size));
    cv::morphologyEx(track_mask, track_mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(track_mask, track_mask, cv::MORPH_CLOSE, kernel);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(track_mask.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    cv::Mat filtered = cv::Mat::zeros(track_mask.size(), CV_8UC1);
    for (std::size_t i = 0; i < contours.size(); ++i) {
      const double area = cv::contourArea(contours[i]);
      const cv::Rect rect = cv::boundingRect(contours[i]);
      if (
        area >= track_config_.min_area &&
        rect.width >= track_config_.min_width_px &&
        rect.height >= track_config_.min_height_px)
      {
        cv::drawContours(filtered, contours, static_cast<int>(i), cv::Scalar(255), cv::FILLED);
      }
    }
    return filtered;
  }

  bool findRowSegment(
    const uchar *row,
    int width,
    int reference_center,
    int *left,
    int *right) const
  {
    int x = 0;
    int best_left = -1;
    int best_right = -1;
    int best_score = std::numeric_limits<int>::min();
    const int min_width = std::max(1, centerline_config_.min_row_width_px);

    while (x < width) {
      while (x < width && row[x] == 0) {
        ++x;
      }
      if (x >= width) {
        break;
      }

      const int run_left = x;
      while (x < width && row[x] > 0) {
        ++x;
      }
      const int run_right = x - 1;
      const int run_width = run_right - run_left + 1;
      if (run_width < min_width) {
        continue;
      }

      const int run_center = (run_left + run_right) / 2;
      int score = run_width * 4 - std::abs(run_center - reference_center);
      if (reference_center >= run_left && reference_center <= run_right) {
        score += width * 4;
      }
      if (score > best_score) {
        best_score = score;
        best_left = run_left;
        best_right = run_right;
      }
    }

    if (best_left < 0 || best_right < 0) {
      return false;
    }
    *left = best_left;
    *right = best_right;
    return true;
  }

  LineTrackResult trackCenterline(const cv::Mat &mask) const
  {
    LineTrackResult result;
    if (mask.empty() || mask.type() != CV_8UC1) {
      return result;
    }

    const int width = mask.cols;
    const int height = mask.rows;
    const int row_step = std::max(1, centerline_config_.row_step_px);
    int reference_center = width / 2;
    int weighted_center_sum = 0;
    int weight_sum = 0;
    int lost_rows = 0;
    const int max_lost_rows = std::max(4, height / 8);
    const int min_valid_rows = std::max(6, height / 8);

    result.left_boundary.assign(height, -1);
    result.right_boundary.assign(height, -1);
    result.center_line.assign(height, -1);
    result.target_center_x = width / 2;

    for (int y = height - 1; y >= 0; y -= row_step) {
      int left = -1;
      int right = -1;
      const uchar *row = mask.ptr<uchar>(y);

      if (findRowSegment(row, width, reference_center, &left, &right)) {
        if (left >= right) {
          ++result.crossed_rows;
        }
        const int center = (left + right) / 2;
        const int weight = height - y + 1;
        result.left_boundary[y] = left;
        result.right_boundary[y] = right;
        result.center_line[y] = center;
        reference_center = center;
        weighted_center_sum += center * weight;
        weight_sum += weight;
        ++result.valid_rows;
        lost_rows = 0;
      } else if (result.valid_rows > 0) {
        ++lost_rows;
        if (lost_rows > max_lost_rows) {
          break;
        }
      }
    }

    result.crossed = result.crossed_rows >= centerline_config_.cross_min_rows;

    if (result.valid_rows < min_valid_rows || weight_sum == 0) {
      result.lost = true;
      result.error = 0;
      result.target_center_x = width / 2;
      return result;
    }

    result.lost = false;
    result.target_center_x = weighted_center_sum / weight_sum;
    result.error = result.target_center_x - width / 2;
    return result;
  }

  bool isCenterlineInvalid(const LineTrackResult &line) const
  {
    if (!centerline_config_.cross_guard_enabled) {
      return false;
    }
    return line.crossed && line.valid_rows > 0;
  }

  std::vector<cv::Point> pointsFromLine(const std::vector<int> &xs) const
  {
    std::vector<cv::Point> points;
    points.reserve(xs.size());
    for (int y = static_cast<int>(xs.size()) - 1; y >= 0; --y) {
      if (xs[static_cast<std::size_t>(y)] >= 0) {
        points.emplace_back(xs[static_cast<std::size_t>(y)], y);
      }
    }
    return points;
  }

  std::vector<cv::Point> smoothCenterline(const std::vector<cv::Point> &points) const
  {
    if (points.size() < 3U) {
      return points;
    }

    const int window = makeOddKernelSize(centerline_config_.smooth_window);
    const int half = window / 2;
    std::vector<cv::Point> smoothed;
    smoothed.reserve(points.size());
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
      const int begin = std::max(0, i - half);
      const int end = std::min(static_cast<int>(points.size()) - 1, i + half);
      int x_sum = 0;
      int count = 0;
      for (int j = begin; j <= end; ++j) {
        x_sum += points[j].x;
        ++count;
      }
      smoothed.emplace_back(
        static_cast<int>(std::lround(static_cast<double>(x_sum) / static_cast<double>(count))),
        points[i].y);
    }
    return smoothed;
  }

  bool isEntryBiasActive(const CourseConfig &course_config) const
  {
    if (
      !course_config.entry_bias_enabled ||
      course_config.entry_bias_offset_px <= 0 ||
      course_config.entry_bias_duration_sec <= 0.0)
    {
      return false;
    }

    const auto elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - entry_bias_start_time_);
    return elapsed.count() <= course_config.entry_bias_duration_sec;
  }

  std::vector<cv::Point> applyEntryBiasIfActive(
    const std::vector<cv::Point> &points,
    const cv::Size &image_size) const
  {
    const CourseConfig course_config = readCourseConfigFromParameterServer();
    if (points.empty() || image_size.width <= 0 || !isEntryBiasActive(course_config)) {
      return points;
    }

    const int sign = course_config.direction == "cw" ? -1 : 1;
    const int offset = sign * course_config.entry_bias_offset_px;
    std::vector<cv::Point> shifted;
    shifted.reserve(points.size());
    for (const auto &point : points) {
      shifted.emplace_back(std::clamp(point.x + offset, 0, image_size.width - 1), point.y);
    }
    return shifted;
  }

  cv::Point selectLookaheadPoint(const std::vector<cv::Point> &centerline, int image_height) const
  {
    const int target_y = pid_config_.lookahead_y_px >= 0 ?
      std::clamp(pid_config_.lookahead_y_px, 0, std::max(0, image_height - 1)) :
      std::clamp(
        image_height - 1 - pid_config_.lookahead_from_bottom_px,
        0,
        std::max(0, image_height - 1));

    cv::Point best = centerline.front();
    int best_distance = std::abs(best.y - target_y);
    for (const auto &point : centerline) {
      const int distance = std::abs(point.y - target_y);
      if (distance < best_distance) {
        best = point;
        best_distance = distance;
      }
    }
    return best;
  }

  double applyPid(double pid_error, PidDebug *debug)
  {
    const auto now_time = std::chrono::steady_clock::now();
    double dt = 0.1;
    double error_diff = 0.0;
    if (pid_state_.initialized) {
      dt = std::chrono::duration<double>(now_time - pid_state_.last_time).count();
      if (dt <= 1e-6) {
        dt = 0.1;
      }
      error_diff = (pid_error - pid_state_.last_error) / dt;
    } else {
      pid_state_.initialized = true;
    }

    pid_state_.error_sum += pid_error * dt;
    const double integral_limit = std::max(0.0, pid_config_.integral_limit);
    if (integral_limit > 0.0) {
      pid_state_.error_sum = std::clamp(pid_state_.error_sum, -integral_limit, integral_limit);
    }

    const double p = pid_config_.kp * pid_error;
    const double i = pid_config_.ki * pid_state_.error_sum;
    const double d = pid_config_.kd * error_diff;
    const double output = p + i + d;
    pid_state_.last_error = pid_error;
    pid_state_.last_time = now_time;

    if (debug != nullptr) {
      debug->pid_error = pid_error;
      debug->pid_p = p;
      debug->pid_i = i;
      debug->pid_d = d;
      debug->pid_output = output;
    }
    return output;
  }

  void resetPidState()
  {
    pid_state_.last_error = 0.0;
    pid_state_.error_sum = 0.0;
    pid_state_.last_time = {};
    pid_state_.initialized = false;
  }

  geometry_msgs::msg::Twist finishPidCommand(const geometry_msgs::msg::Twist &cmd, PidDebug *debug)
  {
    if (std::abs(cmd.linear.x) < 1e-6 && std::abs(cmd.angular.z) < 1e-6) {
      resetPidState();
    }
    if (debug != nullptr) {
      debug->stopped = std::abs(cmd.linear.x) < 1e-6 && std::abs(cmd.angular.z) < 1e-6;
      debug->linear_x = cmd.linear.x;
      debug->angular_z = cmd.angular.z;
    }
    return cmd;
  }

  geometry_msgs::msg::Twist makePidCommand(
    const cv::Mat &track_mask,
    const std::vector<cv::Point> &centerline,
    PidDebug *debug)
  {
    PidDebug local_debug;
    local_debug.mode = "PID";
    local_debug.centerline_points = static_cast<int>(centerline.size());

    if (!pid_config_.enabled) {
      local_debug.mode = "DISABLED";
      if (debug != nullptr) {
        *debug = local_debug;
      }
      return finishPidCommand(oldsix_yellow_make_stopped_twist(), debug);
    }

    if (
      track_mask.empty() ||
      centerline.size() < static_cast<std::size_t>(pid_config_.min_centerline_points))
    {
      local_debug.mode = "LOST";
      if (debug != nullptr) {
        *debug = local_debug;
      }
      return finishPidCommand(oldsix_yellow_make_stopped_twist(), debug);
    }

    const cv::Point target = selectLookaheadPoint(centerline, track_mask.rows);
    const double image_center_x = static_cast<double>(track_mask.cols) / 2.0;
    const double raw_error = image_center_x - static_cast<double>(target.x);
    const double pid_error =
      std::abs(raw_error) < static_cast<double>(pid_config_.deadband_px) ?
      0.0 :
      pid_config_.angular_gain * raw_error / std::max(1.0, image_center_x);
    double angular_z = applyPid(pid_error, &local_debug);
    angular_z = std::clamp(angular_z, -pid_config_.max_angular_z, pid_config_.max_angular_z);

    const double turn_ratio = pid_config_.max_angular_z > 1e-6 ?
      std::clamp(std::abs(angular_z) / pid_config_.max_angular_z, 0.0, 1.0) : 0.0;
    const double max_speed = std::max(0.0, pid_config_.linear_speed);
    const double min_speed = std::clamp(pid_config_.min_linear_speed, 0.0, max_speed);
    const double linear_x = max_speed - (max_speed - min_speed) * turn_ratio;

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = linear_x;
    cmd.angular.z = angular_z;

    local_debug.valid = true;
    local_debug.stopped = false;
    local_debug.target_x = target.x;
    local_debug.target_y = target.y;
    local_debug.error_px = static_cast<int>(std::lround(raw_error));
    local_debug.angular_z = angular_z;
    local_debug.linear_x = linear_x;
    if (debug != nullptr) {
      *debug = local_debug;
    }
    return finishPidCommand(cmd, debug);
  }

  geometry_msgs::msg::Twist makeCrossInvalidCommand(PidDebug *debug, const LineTrackResult &line)
  {
    geometry_msgs::msg::Twist cmd;
    if (centerline_config_.hold_last_cmd_on_cross && has_last_valid_cmd_) {
      cmd = last_valid_cmd_;
    } else {
      cmd = oldsix_yellow_make_stopped_twist();
    }

    if (debug != nullptr) {
      debug->valid = true;
      debug->stopped = std::abs(cmd.linear.x) < 1e-6 && std::abs(cmd.angular.z) < 1e-6;
      debug->centerline_points = 0;
      debug->target_x = -1;
      debug->target_y = -1;
      debug->error_px = 0;
      debug->linear_x = cmd.linear.x;
      debug->angular_z = cmd.angular.z;
      debug->mode = "CROSS_INVALID rows=" + std::to_string(line.crossed_rows);
    }

    return cmd;
  }

  void rememberLastValidCommand(const geometry_msgs::msg::Twist &cmd, const PidDebug &debug)
  {
    if (!debug.valid || debug.mode != "PID") {
      return;
    }
    last_valid_cmd_ = cmd;
    has_last_valid_cmd_ = true;
  }

  void publishDriveCommand(const geometry_msgs::msg::Twist &cmd, const PidDebug &debug)
  {
    if (!debug.valid && !pid_config_.stop_on_lost) {
      return;
    }

    const auto now_time = std::chrono::steady_clock::now();
    if (pid_config_.cmd_vel_publish_hz > 0.0) {
      const auto min_period = std::chrono::duration<double>(1.0 / pid_config_.cmd_vel_publish_hz);
      if (
        last_cmd_vel_publish_ != std::chrono::steady_clock::time_point{} &&
        now_time - last_cmd_vel_publish_ <
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(min_period))
      {
        return;
      }
    }
    last_cmd_vel_publish_ = now_time;
    cmd_vel_pub_->publish(cmd);
  }

  cv::Mat makeOptionalMorphKernel(int size) const
  {
    if (size <= 1) {
      return cv::Mat();
    }
    size = makeOddKernelSize(size);
    return cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(size, size));
  }

  cv::Rect makeRedTextRoi(const cv::Size &image_size, const CourseConfig &course_config) const
  {
    if (image_size.width <= 0 || image_size.height <= 0) {
      return cv::Rect();
    }

    const double width_ratio = std::clamp(red_text_config_.roi_width_ratio, 0.0, 1.0);
    const double height_ratio = std::clamp(red_text_config_.roi_height_ratio, 0.0, 1.0);
    const int width = std::clamp(
      static_cast<int>(std::lround(static_cast<double>(image_size.width) * width_ratio)),
      1,
      image_size.width);
    const int height = std::clamp(
      static_cast<int>(std::lround(static_cast<double>(image_size.height) * height_ratio)),
      1,
      image_size.height);
    const int x = course_config.direction == "cw" ? 0 : image_size.width - width;
    return cv::Rect(x, 0, width, height);
  }

  cv::Mat filterRedTextMask(const cv::Mat &mask) const
  {
    cv::Mat filtered = mask.clone();
    const cv::Mat open_kernel = makeOptionalMorphKernel(red_text_config_.open_kernel);
    const cv::Mat close_kernel = makeOptionalMorphKernel(red_text_config_.close_kernel);
    const cv::Mat dilate_kernel = makeOptionalMorphKernel(red_text_config_.dilate_kernel);

    if (!open_kernel.empty()) {
      cv::morphologyEx(filtered, filtered, cv::MORPH_OPEN, open_kernel);
    }
    if (!close_kernel.empty()) {
      cv::morphologyEx(filtered, filtered, cv::MORPH_CLOSE, close_kernel);
    }
    if (!dilate_kernel.empty()) {
      cv::dilate(filtered, filtered, dilate_kernel);
    }

    return filtered;
  }

  RedTextDebug detectRedTextLikeRegion(const cv::Mat &image_bgr, const CourseConfig &course_config) const
  {
    RedTextDebug debug;
    debug.direction = course_config.direction;
    debug.turn_consumed = red_turn_consumed_;
    debug.roi = makeRedTextRoi(image_bgr.size(), course_config);
    if (image_bgr.empty() || debug.roi.empty()) {
      return debug;
    }

    cv::Mat hsv;
    cv::cvtColor(image_bgr(debug.roi), hsv, cv::COLOR_BGR2HSV);

    cv::Mat mask_low;
    cv::Mat mask_high;
    cv::inRange(
      hsv,
      cv::Scalar(
        std::min(red_text_config_.h1_min, red_text_config_.h1_max),
        std::min(red_text_config_.s_min, red_text_config_.s_max),
        std::min(red_text_config_.v_min, red_text_config_.v_max)),
      cv::Scalar(
        std::max(red_text_config_.h1_min, red_text_config_.h1_max),
        std::max(red_text_config_.s_min, red_text_config_.s_max),
        std::max(red_text_config_.v_min, red_text_config_.v_max)),
      mask_low);
    cv::inRange(
      hsv,
      cv::Scalar(
        std::min(red_text_config_.h2_min, red_text_config_.h2_max),
        std::min(red_text_config_.s_min, red_text_config_.s_max),
        std::min(red_text_config_.v_min, red_text_config_.v_max)),
      cv::Scalar(
        std::max(red_text_config_.h2_min, red_text_config_.h2_max),
        std::max(red_text_config_.s_min, red_text_config_.s_max),
        std::max(red_text_config_.v_min, red_text_config_.v_max)),
      mask_high);

    cv::Mat red_mask;
    cv::bitwise_or(mask_low, mask_high, red_mask);
    red_mask = filterRedTextMask(red_mask);

    debug.red_pixels = cv::countNonZero(red_mask);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(red_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto &contour : contours) {
      debug.largest_area_px = std::max(debug.largest_area_px, cv::contourArea(contour));
    }

    debug.detected =
      debug.red_pixels >= red_text_config_.min_red_pixels &&
      debug.largest_area_px >= red_text_config_.min_red_area_px;
    return debug;
  }

  geometry_msgs::msg::Twist makeRedTurnCommand(const CourseConfig &course_config, PidDebug *debug) const
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = red_turn_config_.linear_speed;
    const double sign = course_config.direction == "cw" ? 1.0 : -1.0;
    cmd.angular.z = sign * red_turn_config_.angular_z_abs;

    if (debug != nullptr) {
      debug->valid = true;
      debug->stopped = false;
      debug->linear_x = cmd.linear.x;
      debug->angular_z = cmd.angular.z;
      debug->mode = "RED_TURN " + course_config.direction;
    }
    return cmd;
  }

  geometry_msgs::msg::Twist applyRedTextTrigger(
    const cv::Mat &crop_bgr,
    const geometry_msgs::msg::Twist &base_cmd,
    PidDebug *debug,
    RedTextDebug *red_debug)
  {
    const CourseConfig course_config = readCourseConfigFromParameterServer();
    RedTextDebug local_debug;
    local_debug.direction = course_config.direction;
    local_debug.turn_consumed = red_turn_consumed_;

    const auto now_time = std::chrono::steady_clock::now();
    const bool active_turn =
      now_time < red_turn_until_ && !red_turn_direction_.empty();
    if (active_turn) {
      const double remaining = std::chrono::duration<double>(red_turn_until_ - now_time).count();
      local_debug.roi = makeRedTextRoi(crop_bgr.size(), course_config);
      local_debug.turn_active = true;
      local_debug.turn_consumed = red_turn_consumed_;
      local_debug.turn_remaining_sec = std::max(0.0, remaining);
      local_debug.direction = red_turn_direction_;
      if (red_debug != nullptr) {
        *red_debug = local_debug;
      }
      CourseConfig turn_course = course_config;
      turn_course.direction = red_turn_direction_;
      return makeRedTurnCommand(turn_course, debug);
    }

    if (!red_text_config_.enabled || !red_turn_config_.enabled) {
      if (red_debug != nullptr) {
        *red_debug = local_debug;
      }
      return base_cmd;
    }

    const double elapsed_sec =
      std::chrono::duration<double>(now_time - node_start_time_).count();
    local_debug.detection_allowed = elapsed_sec >= red_text_config_.start_delay_sec;
    if (!local_debug.detection_allowed) {
      local_debug.roi = makeRedTextRoi(crop_bgr.size(), course_config);
      if (red_debug != nullptr) {
        *red_debug = local_debug;
      }
      return base_cmd;
    }

    local_debug = detectRedTextLikeRegion(crop_bgr, course_config);
    local_debug.detection_allowed = true;
    local_debug.turn_consumed = red_turn_consumed_;

    if (
      local_debug.detected &&
      red_turn_config_.hold_sec > 0.0 &&
      (!red_text_config_.single_shot || !red_turn_consumed_))
    {
      red_turn_direction_ = course_config.direction;
      red_turn_until_ = now_time + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(red_turn_config_.hold_sec));
      red_turn_consumed_ = true;
      markRedTextTriggered();
      resetPidState();

      local_debug.turn_triggered = true;
      local_debug.turn_active = true;
      local_debug.turn_consumed = red_turn_consumed_;
      local_debug.turn_remaining_sec = red_turn_config_.hold_sec;
      if (red_debug != nullptr) {
        *red_debug = local_debug;
      }
      return makeRedTurnCommand(course_config, debug);
    }

    if (red_debug != nullptr) {
      *red_debug = local_debug;
    }
    return base_cmd;
  }

  void drawTrackedBoundary(cv::Mat &output, const LineTrackResult &line) const
  {
    const std::vector<cv::Point> left_points = pointsFromLine(line.left_boundary);
    const std::vector<cv::Point> right_points = pointsFromLine(line.right_boundary);
    if (left_points.size() >= 2U) {
      cv::polylines(
        output,
        std::vector<std::vector<cv::Point>>{left_points},
        false,
        cv::Scalar(0, 0, 255),
        track_config_.line_thickness_px,
        cv::LINE_AA);
    }
    if (right_points.size() >= 2U) {
      cv::polylines(
        output,
        std::vector<std::vector<cv::Point>>{right_points},
        false,
        cv::Scalar(0, 255, 0),
        track_config_.line_thickness_px,
        cv::LINE_AA);
    }
  }

  void drawCenterline(cv::Mat &output, const std::vector<cv::Point> &centerline, const cv::Scalar &color) const
  {
    if (centerline.size() >= 2U) {
      cv::polylines(
        output,
        std::vector<std::vector<cv::Point>>{centerline},
        false,
        color,
        centerline_config_.thickness_px,
        cv::LINE_AA);
    } else if (centerline.size() == 1U) {
      cv::circle(output, centerline.front(), 3, color, cv::FILLED, cv::LINE_AA);
    }
  }

  void drawPidDebug(cv::Mat &result, const PidDebug &debug) const
  {
    if (debug.target_x >= 0 && debug.target_y >= 0) {
      cv::circle(result, cv::Point(debug.target_x, debug.target_y), 6, cv::Scalar(0, 255, 255), -1);
    }
    const int image_center_x = result.cols / 2;
    cv::line(result, cv::Point(image_center_x, 0), cv::Point(image_center_x, result.rows - 1), cv::Scalar(128, 128, 128), 1, cv::LINE_AA);
    drawLabel(result, "mode: " + debug.mode, cv::Point(12, 28));
    drawLabel(result, "points: " + std::to_string(debug.centerline_points), cv::Point(12, 56));
    drawLabel(
      result,
      "err: " + std::to_string(debug.error_px) + " wz: " + std::to_string(debug.angular_z).substr(0, 5),
      cv::Point(12, 84));
    drawLabel(result, "vx: " + std::to_string(debug.linear_x).substr(0, 5), cv::Point(12, 112));
    if (debug.mode.find("CROSS_INVALID") != std::string::npos) {
      drawLabel(result, "centerline invalid: boundary crossed", cv::Point(12, 140));
    }
  }

  void drawRedTextDebug(cv::Mat &result, const RedTextDebug &debug) const
  {
    if (!debug.roi.empty()) {
      const cv::Scalar color = debug.turn_active ? cv::Scalar(0, 255, 255) :
        (debug.detected ? cv::Scalar(0, 0, 255) : cv::Scalar(180, 180, 180));
      cv::rectangle(result, debug.roi, color, 2, cv::LINE_AA);
    }

    const std::string detect_state = debug.detected ? "YES" : "NO";
    drawLabel(
      result,
      "red text: " + detect_state + " px=" + std::to_string(debug.red_pixels),
      cv::Point(12, 140));
    drawLabel(
      result,
      "red area: " + std::to_string(debug.largest_area_px).substr(0, 5),
      cv::Point(12, 168));

    if (!debug.detection_allowed) {
      drawLabel(result, "red wait", cv::Point(12, 196));
    }
    if (debug.turn_active || debug.turn_triggered) {
      drawLabel(
        result,
        "RED TURN " + debug.direction + " " +
        std::to_string(debug.turn_remaining_sec).substr(0, 4) + "s",
        cv::Point(12, 224));
    } else if (debug.turn_consumed) {
      drawLabel(result, "red turn consumed", cv::Point(12, 224));
    }
  }

  cv::Mat resizeToWidth(const cv::Mat &image, int width) const
  {
    const double scale = static_cast<double>(width) / static_cast<double>(image.cols);
    cv::Mat output;
    cv::resize(image, output, cv::Size(width, std::max(1, static_cast<int>(image.rows * scale))));
    return output;
  }

  cv::Mat padToHeight(const cv::Mat &image, int target_height) const
  {
    if (image.rows >= target_height) {
      return image;
    }
    cv::Mat padded(target_height, image.cols, image.type(), cv::Scalar::all(0));
    image.copyTo(padded(cv::Rect(0, 0, image.cols, image.rows)));
    return padded;
  }

  cv::Mat makeDashboard(const cv::Mat &raw, const cv::Mat &result) const
  {
    constexpr int panel_width = 560;
    cv::Mat raw_view = resizeToWidth(raw, panel_width);
    cv::Mat result_view = resizeToWidth(result, panel_width);
    drawLabel(raw_view, "USB Raw", cv::Point(12, 30));
    drawLabel(result_view, "Fusion PID", cv::Point(12, 30));
    const int target_height = std::max(raw_view.rows, result_view.rows);
    raw_view = padToHeight(raw_view, target_height);
    result_view = padToHeight(result_view, target_height);
    cv::Mat dashboard;
    cv::hconcat(raw_view, result_view, dashboard);
    return dashboard;
  }

  void publishImages(
    const std_msgs::msg::Header &input_header,
    const cv::Mat &track_mask,
    const cv::Mat &dashboard)
  {
    std_msgs::msg::Header header = input_header;
    if (header.frame_id.empty()) {
      header.frame_id = frame_id_;
    }
    if (header.stamp.sec == 0 && header.stamp.nanosec == 0) {
      header.stamp = now();
    }

    track_mask_pub_->publish(*cv_bridge::CvImage(header, sensor_msgs::image_encodings::MONO8, track_mask).toImageMsg());
    if (debug_config_.publish_dashboard && !dashboard.empty()) {
      dashboard_pub_->publish(*cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, dashboard).toImageMsg());
    }
  }

  void printDebugThrottled(
    const cv::Rect &crop_rect,
    const PidDebug &debug,
    const LineTrackResult &line,
    const RedTextDebug &red_debug)
  {
    if (debug_config_.print_interval_sec <= 0.0) {
      return;
    }
    const auto now_time = std::chrono::steady_clock::now();
    const auto interval = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(debug_config_.print_interval_sec));
    if (now_time - last_debug_print_ < interval) {
      return;
    }
    RCLCPP_INFO(
      get_logger(),
      "crop=(%d,%d,%d,%d) mode=%s points=%d valid_rows=%d crossed_rows=%d line_lost=%s target=(%d,%d) err=%d v=%.2f wz=%.2f red_allowed=%s red_detected=%s red_px=%d red_area=%.1f red_turn=%s dir=%s remain=%.2f consumed=%s",
      crop_rect.x,
      crop_rect.y,
      crop_rect.width,
      crop_rect.height,
      debug.mode.c_str(),
      debug.centerline_points,
      line.valid_rows,
      line.crossed_rows,
      line.lost ? "true" : "false",
      debug.target_x,
      debug.target_y,
      debug.error_px,
      debug.linear_x,
      debug.angular_z,
      red_debug.detection_allowed ? "true" : "false",
      red_debug.detected ? "true" : "false",
      red_debug.red_pixels,
      red_debug.largest_area_px,
      red_debug.turn_active ? "true" : "false",
      red_debug.direction.c_str(),
      red_debug.turn_remaining_sec,
      red_debug.turn_consumed ? "true" : "false");
    last_debug_print_ = now_time;
  }

  std::string image_topic_{"/nv12"};
  std::string frame_id_{"camera"};

  int crop_x_{45};
  int crop_y_{180};
  int crop_width_{550};
  int crop_height_{300};

  int h_min_{43};
  int h_max_{179};
  int s_min_{34};
  int s_max_{255};
  int v_min_{0};
  int v_max_{255};
  int l_min_{0};
  int l_max_{255};
  int a_min_{0};
  int a_max_{255};
  int b_min_{124};
  int b_max_{255};
  int kernel_size_{7};
  int min_area_{2621};
  int dilate_iterations_{3};
  int keep_largest_{0};
  int fusion_mode_{kOrFusion};

  TrackConfig track_config_;
  CenterlineConfig centerline_config_;
  PidConfig pid_config_;
  DebugConfig debug_config_;
  CourseConfig course_config_;
  RedTextTriggerConfig red_text_config_;
  RedTurnConfig red_turn_config_;
  std::string red_text_trigger_last_trigger_;
  PidState pid_state_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr track_mask_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr dashboard_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_callback_handle_;
  std::chrono::steady_clock::time_point node_start_time_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point entry_bias_start_time_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point last_cmd_vel_publish_{};
  std::chrono::steady_clock::time_point last_debug_print_{std::chrono::steady_clock::now()};
  std::chrono::steady_clock::time_point red_turn_until_{};
  geometry_msgs::msg::Twist last_valid_cmd_;
  std::string red_turn_direction_;
  bool has_last_valid_cmd_{false};
  bool red_turn_consumed_{false};
};

using namespace std::chrono_literals;

namespace
{
std::string fallbackSourceConfigPath(const std::string & filename)
{
  return "/home/ljq/NewDisk/sunrise/niubi_ws/src/liu_dine/config/config/" + filename;
}

std::string packageConfigPath(const std::string & filename)
{
  try {
    return ament_index_cpp::get_package_share_directory("liu_dine") + "/config/config/" + filename;
  } catch (const std::exception &) {
    return fallbackSourceConfigPath(filename);
  }
}

std::string normalizeNodeName(const std::string & node_name)
{
  if (node_name.empty()) {
    return "/";
  }
  return node_name.front() == '/' ? node_name : "/" + node_name;
}

std::string trimWhitespace(const std::string & text)
{
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}
}  // namespace

class OldSixStateMachine : public rclcpp::Node
{
public:
  using GetParameters = rcl_interfaces::srv::GetParameters;
  using ManageLifecycleNodes = nav2_msgs::srv::ManageLifecycleNodes;
  using PerceptionTargets = ai_msgs::msg::PerceptionTargets;

  explicit OldSixStateMachine(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("fusion_nav_yellow_point_state_machine", options)
  {
    loadParameters();

    status_pub_ = create_publisher<std_msgs::msg::String>(
      status_topic_, rclcpp::QoS(10).reliable().transient_local());
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 10,
      std::bind(&OldSixStateMachine::odomCallback, this, std::placeholders::_1));
    multi_nav_status_sub_ = create_subscription<std_msgs::msg::String>(
      multi_nav_status_topic_, rclcpp::QoS(10).reliable().transient_local(),
      std::bind(&OldSixStateMachine::multiNavStatusCallback, this, std::placeholders::_1));
    yolo_targets_sub_ = create_subscription<PerceptionTargets>(
      yolo_targets_topic_, 10,
      std::bind(&OldSixStateMachine::yoloTargetsCallback, this, std::placeholders::_1));

    qr_param_client_ = create_client<GetParameters>(
      normalizeNodeName(qr_node_name_) + "/get_parameters");
    yellow_param_client_ = create_client<GetParameters>(
      normalizeNodeName(yellow_node_name_) + "/get_parameters");
    for (const auto & service_name : nav_lifecycle_manager_services_) {
      nav_lifecycle_clients_.push_back({service_name, create_client<ManageLifecycleNodes>(service_name)});
    }

    qr_poll_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / poll_qr_param_hz_)),
      std::bind(&OldSixStateMachine::pollQrParameter, this));
    yellow_red_poll_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / poll_yellow_red_param_hz_)),
      std::bind(&OldSixStateMachine::pollYellowRedParameter, this));
    nav_shutdown_timer_ = create_wall_timer(
      200ms, std::bind(&OldSixStateMachine::processNavShutdown, this));
    start_timer_ = create_wall_timer(200ms, [this]() {
      start_timer_->cancel();
      enterLineFollowing();
    });

    publishStatus("starting");
    RCLCPP_INFO(get_logger(), "oldsix integrated state machine started");
  }

  ~OldSixStateMachine() override
  {
    stopCurrentModule();
    publishStopCommand();
  }

  void setExecutor(rclcpp::Executor * executor)
  {
    executor_ = executor;
  }

private:
  enum class State
  {
    STARTING,
    LINE_FOLLOWING,
    QR_APPROACH,
    MULTI_POINT_NAV,
    NAV_SHUTDOWN,
    YELLOW_CHANNEL,
    AFTER_YELLOW_LINE_FOLLOWING,
    ERROR
  };

  struct LifecycleClientState
  {
    std::string service_name;
    rclcpp::Client<ManageLifecycleNodes>::SharedPtr client;
  };

  void loadParameters()
  {
    package_name_ = declare_parameter<std::string>("package_name", package_name_);
    status_topic_ = declare_parameter<std::string>("status_topic", status_topic_);
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", cmd_vel_topic_);
    odom_topic_ = declare_parameter<std::string>("odom_topic", odom_topic_);
    line_exit_x_ = declare_parameter<double>("line_exit_x", line_exit_x_);

    qr_node_name_ = declare_parameter<std::string>("qr_node_name", qr_node_name_);
    qr_result_param_ = declare_parameter<std::string>("qr_result_param", qr_result_param_);
    poll_qr_param_hz_ = std::max(
      0.1, declare_parameter<double>("poll_qr_param_hz", poll_qr_param_hz_));
    multi_nav_status_topic_ = declare_parameter<std::string>(
      "multi_nav_status_topic", multi_nav_status_topic_);

    yellow_node_name_ = declare_parameter<std::string>("yellow_node_name", yellow_node_name_);
    yellow_red_trigger_param_ = declare_parameter<std::string>(
      "yellow_red_trigger_param", yellow_red_trigger_param_);
    poll_yellow_red_param_hz_ = std::max(
      0.1, declare_parameter<double>("poll_yellow_red_param_hz", poll_yellow_red_param_hz_));
    yolo_targets_topic_ = declare_parameter<std::string>(
      "yolo_targets_topic", yolo_targets_topic_);
    point_label_ = declare_parameter<std::string>("point_label", point_label_);
    point_confidence_threshold_ = std::max(
      0.0, declare_parameter<double>("point_confidence_threshold", point_confidence_threshold_));
    point_detection_timeout_sec_ = std::max(
      0.0, declare_parameter<double>("point_detection_timeout_sec", point_detection_timeout_sec_));

    publish_stop_on_transition_ = declare_parameter<bool>(
      "publish_stop_on_transition", publish_stop_on_transition_);
    stop_publish_repeats_ = std::max(
      1, static_cast<int>(declare_parameter<int64_t>(
        "stop_publish_repeats", stop_publish_repeats_)));
    stop_publish_interval_sec_ = std::max(
      0.0, declare_parameter<double>("stop_publish_interval_sec", stop_publish_interval_sec_));
    nav_shutdown_timeout_sec_ = std::max(
      0.1, declare_parameter<double>("nav_shutdown_timeout_sec", nav_shutdown_timeout_sec_));

    line_params_file_ = declare_parameter<std::string>("line_params_file", "");
    qr_params_file_ = declare_parameter<std::string>("qr_params_file", "");
    multi_nav_params_file_ = declare_parameter<std::string>("multi_nav_params_file", "");
    multi_nav_anticlockwise_params_file_ = declare_parameter<std::string>(
      "multi_nav_anticlockwise_params_file", "");
    multi_nav_clockwise_params_file_ = declare_parameter<std::string>(
      "multi_nav_clockwise_params_file", "");
    yellow_params_file_ = declare_parameter<std::string>("yellow_params_file", "");
    after_yellow_line_params_file_ = declare_parameter<std::string>(
      "after_yellow_line_params_file", "");

    if (line_params_file_.empty()) {
      line_params_file_ = packageConfigPath("pure_line_follower.yaml");
    }
    if (qr_params_file_.empty()) {
      qr_params_file_ = packageConfigPath("qr_approach_reader.yaml");
    }
    if (multi_nav_params_file_.empty()) {
      multi_nav_params_file_ = packageConfigPath("multi_point_nav.yaml");
    }
    if (multi_nav_anticlockwise_params_file_.empty()) {
      multi_nav_anticlockwise_params_file_ = packageConfigPath(
        "multi_point_nav_anticlockwise.yaml");
    }
    if (multi_nav_clockwise_params_file_.empty()) {
      multi_nav_clockwise_params_file_ = packageConfigPath(
        "multi_point_nav_clockwise.yaml");
    }
    if (yellow_params_file_.empty()) {
      yellow_params_file_ = packageConfigPath("yellow_channel.yaml");
    }
    if (after_yellow_line_params_file_.empty()) {
      after_yellow_line_params_file_ = packageConfigPath(
        "pure_line_follower_after_yellow.yaml");
    }

    nav_lifecycle_manager_services_ = declare_parameter<std::vector<std::string>>(
      "nav_lifecycle_manager_services", nav_lifecycle_manager_services_);
  }

  rclcpp::NodeOptions moduleOptions(const std::string & params_file) const
  {
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    if (!params_file.empty()) {
      options.arguments({"--ros-args", "--params-file", params_file});
    }
    return options;
  }

  template<typename Module>
  bool startModule(const std::string & module_name, const std::string & params_file)
  {
    if (executor_ == nullptr) {
      RCLCPP_ERROR(get_logger(), "Cannot start %s before executor is assigned", module_name.c_str());
      return false;
    }

    try {
      auto module = std::make_shared<Module>(moduleOptions(params_file));
      executor_->add_node(module);
      current_module_ = module;
      current_module_name_ = module_name;
      RCLCPP_INFO(
        get_logger(), "Started integrated module %s with params %s",
        module_name.c_str(), params_file.c_str());
      return true;
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(
        get_logger(), "Failed to create integrated module %s: %s",
        module_name.c_str(), exception.what());
      return false;
    }
  }

  void stopCurrentModule()
  {
    if (!current_module_) {
      return;
    }

    const std::string name = current_module_name_;
    if (executor_ != nullptr) {
      executor_->remove_node(current_module_);
    }
    current_module_.reset();
    current_module_name_.clear();
    RCLCPP_INFO(get_logger(), "Stopped integrated module %s", name.c_str());
    publishStopCommand();
  }

  void enterLineFollowing()
  {
    if (state_ == State::LINE_FOLLOWING) {
      return;
    }
    stopCurrentModule();
    state_ = State::LINE_FOLLOWING;
    publishStatus("line_following");
    if (!startModule<PPriorityLineFollower>("pure_line_follower", line_params_file_)) {
      enterError("failed to start pure_line_follower");
    }
  }

  void enterQrApproach()
  {
    if (state_ == State::QR_APPROACH) {
      return;
    }
    stopCurrentModule();
    state_ = State::QR_APPROACH;
    qr_param_request_pending_ = false;
    selected_multi_nav_params_file_.clear();
    publishStatus("qr_approach");
    if (!startModule<QrApproachReader>("qr_approach_reader", qr_params_file_)) {
      enterError("failed to start qr_approach_reader");
    }
  }

  void enterMultiPointNav()
  {
    if (state_ == State::MULTI_POINT_NAV) {
      return;
    }
    stopCurrentModule();
    state_ = State::MULTI_POINT_NAV;
    multi_nav_became_active_ = false;
    publishStatus("multi_point_nav");
    const auto & params = selected_multi_nav_params_file_.empty() ?
      multi_nav_params_file_ : selected_multi_nav_params_file_;
    if (!startModule<MultiPointNav>("multi_point_nav", params)) {
      enterError("failed to start multi_point_nav");
    }
  }

  void enterNavShutdown()
  {
    if (
      state_ == State::NAV_SHUTDOWN || state_ == State::YELLOW_CHANNEL ||
      state_ == State::AFTER_YELLOW_LINE_FOLLOWING)
    {
      return;
    }

    stopCurrentModule();
    state_ = State::NAV_SHUTDOWN;
    nav_shutdown_requests_sent_ = false;
    nav_shutdown_failed_ = false;
    nav_shutdown_pending_ = 0;
    nav_shutdown_started_at_ = std::chrono::steady_clock::now();
    publishStopCommand();
    publishStatus("nav_shutdown");
  }

  void enterYellowChannel()
  {
    if (state_ == State::YELLOW_CHANNEL) {
      return;
    }
    stopCurrentModule();
    state_ = State::YELLOW_CHANNEL;
    yellow_red_param_request_pending_ = false;
    yellow_red_trigger_value_.clear();
    latest_point_detected_ = false;
    last_point_seen_at_ = {};
    publishStatus("yellow_channel");
    if (!startModule<SingleCetnerlineParam>("yellow_channel", yellow_params_file_)) {
      enterError("failed to start yellow_channel");
    }
  }

  void enterAfterYellowLineFollowing()
  {
    if (state_ == State::AFTER_YELLOW_LINE_FOLLOWING) {
      return;
    }
    stopCurrentModule();
    state_ = State::AFTER_YELLOW_LINE_FOLLOWING;
    publishStatus("after_yellow_line_following");
    if (!startModule<PPriorityLineFollower>(
        "pure_line_follower_after_yellow", after_yellow_line_params_file_))
    {
      enterError("failed to start pure_line_follower_after_yellow");
    }
  }

  void enterError(const std::string & reason)
  {
    if (state_ == State::ERROR) {
      return;
    }
    stopCurrentModule();
    state_ = State::ERROR;
    publishStopCommand();
    publishStatus("error");
    RCLCPP_ERROR(get_logger(), "State machine entered ERROR: %s", reason.c_str());
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (state_ != State::LINE_FOLLOWING) {
      return;
    }
    if (msg->pose.pose.position.x > line_exit_x_) {
      RCLCPP_INFO(
        get_logger(), "odom x %.3f > %.3f, switching to QR approach",
        msg->pose.pose.position.x, line_exit_x_);
      enterQrApproach();
    }
  }

  void pollQrParameter()
  {
    if (state_ != State::QR_APPROACH || qr_param_request_pending_) {
      return;
    }
    if (!qr_param_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "waiting for QR parameter service: %s/get_parameters",
        normalizeNodeName(qr_node_name_).c_str());
      return;
    }

    auto request = std::make_shared<GetParameters::Request>();
    request->names.push_back(qr_result_param_);
    qr_param_request_pending_ = true;
    qr_param_client_->async_send_request(
      request, [this](rclcpp::Client<GetParameters>::SharedFuture future) {
        qr_param_request_pending_ = false;
        if (state_ != State::QR_APPROACH) {
          return;
        }
        try {
          const auto response = future.get();
          if (response->values.empty()) {
            return;
          }
          const std::string result = trimWhitespace(response->values.front().string_value);
          if (result.empty()) {
            return;
          }
          if (result == "AntiClockWise") {
            selected_multi_nav_params_file_ = multi_nav_anticlockwise_params_file_;
          } else if (result == "ClockWise") {
            selected_multi_nav_params_file_ = multi_nav_clockwise_params_file_;
          } else {
            enterError("unsupported QR result: " + result);
            return;
          }
          RCLCPP_INFO(
            get_logger(), "QR result=%s, selected params=%s",
            result.c_str(), selected_multi_nav_params_file_.c_str());
          enterMultiPointNav();
        } catch (const std::exception & exception) {
          enterError(std::string("QR parameter request failed: ") + exception.what());
        }
      });
  }

  void multiNavStatusCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    if (state_ != State::MULTI_POINT_NAV) {
      return;
    }

    const std::string & status = msg->data;
    if (
      status == "waiting_server" || status.rfind("running:", 0) == 0 ||
      status.rfind("succeeded:", 0) == 0)
    {
      multi_nav_became_active_ = true;
      return;
    }
    if (status == "all_succeeded") {
      enterNavShutdown();
    } else if (status.rfind("failed:", 0) == 0) {
      enterError("multi_point_nav status: " + status);
    } else if (status == "stopped" && multi_nav_became_active_) {
      enterError("multi_point_nav stopped before all waypoints succeeded");
    }
  }

  void yoloTargetsCallback(const PerceptionTargets::SharedPtr msg)
  {
    if (state_ != State::YELLOW_CHANNEL || !msg) {
      return;
    }
    latest_point_detected_ = messageHasPoint(*msg);
    if (latest_point_detected_) {
      last_point_seen_at_ = std::chrono::steady_clock::now();
      tryEnterAfterYellowLineFollowing("point detected");
    }
  }

  bool messageHasPoint(const PerceptionTargets & targets_msg) const
  {
    for (const auto & target : targets_msg.targets) {
      if (target.type != point_label_ || target.rois.empty()) {
        continue;
      }
      if (target.rois.front().confidence > point_confidence_threshold_) {
        return true;
      }
    }
    return false;
  }

  bool hasRecentPointDetection() const
  {
    if (!latest_point_detected_) {
      return false;
    }
    if (point_detection_timeout_sec_ <= 0.0) {
      return true;
    }
    if (last_point_seen_at_ == std::chrono::steady_clock::time_point{}) {
      return false;
    }
    const double age_sec = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_point_seen_at_).count();
    return age_sec <= point_detection_timeout_sec_;
  }

  void pollYellowRedParameter()
  {
    if (state_ != State::YELLOW_CHANNEL || yellow_red_param_request_pending_) {
      return;
    }
    if (!yellow_param_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "waiting for yellow parameter service: %s/get_parameters",
        normalizeNodeName(yellow_node_name_).c_str());
      return;
    }

    auto request = std::make_shared<GetParameters::Request>();
    request->names.push_back(yellow_red_trigger_param_);
    yellow_red_param_request_pending_ = true;
    yellow_param_client_->async_send_request(
      request, [this](rclcpp::Client<GetParameters>::SharedFuture future) {
        yellow_red_param_request_pending_ = false;
        if (state_ != State::YELLOW_CHANNEL) {
          return;
        }
        try {
          const auto response = future.get();
          if (response->values.empty()) {
            return;
          }
          const std::string trigger = response->values.front().string_value;
          if (trigger.empty()) {
            yellow_red_trigger_value_.clear();
            return;
          }
          yellow_red_trigger_value_ = trigger;
          tryEnterAfterYellowLineFollowing("red trigger parameter detected");
        } catch (const std::exception & exception) {
          enterError(std::string("yellow parameter request failed: ") + exception.what());
        }
      });
  }

  void tryEnterAfterYellowLineFollowing(const std::string & reason)
  {
    if (
      state_ != State::YELLOW_CHANNEL || yellow_red_trigger_value_.empty() ||
      !hasRecentPointDetection())
    {
      return;
    }
    RCLCPP_INFO(
      get_logger(), "red trigger and point are ready (%s); switching to final line following",
      reason.c_str());
    enterAfterYellowLineFollowing();
  }

  void processNavShutdown()
  {
    if (state_ != State::NAV_SHUTDOWN) {
      return;
    }
    const auto elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - nav_shutdown_started_at_);
    if (elapsed.count() > nav_shutdown_timeout_sec_) {
      enterError("timeout while shutting down Nav2 lifecycle managers");
      return;
    }
    if (nav_lifecycle_clients_.empty()) {
      enterYellowChannel();
      return;
    }
    if (!nav_shutdown_requests_sent_) {
      for (const auto & client_state : nav_lifecycle_clients_) {
        if (!client_state.client->service_is_ready()) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "waiting for Nav2 lifecycle service: %s",
            client_state.service_name.c_str());
          return;
        }
      }
      sendNavShutdownRequests();
      return;
    }
    if (nav_shutdown_pending_ == 0) {
      if (nav_shutdown_failed_) {
        enterError("Nav2 lifecycle shutdown request failed");
      } else {
        publishStopCommand();
        enterYellowChannel();
      }
    }
  }

  void sendNavShutdownRequests()
  {
    nav_shutdown_requests_sent_ = true;
    nav_shutdown_pending_ = nav_lifecycle_clients_.size();
    for (const auto & client_state : nav_lifecycle_clients_) {
      auto request = std::make_shared<ManageLifecycleNodes::Request>();
      request->command = ManageLifecycleNodes::Request::SHUTDOWN;
      client_state.client->async_send_request(
        request, [this](rclcpp::Client<ManageLifecycleNodes>::SharedFuture future) {
          bool success = false;
          try {
            success = future.get()->success;
          } catch (const std::exception &) {
            success = false;
          }
          if (!success) {
            nav_shutdown_failed_ = true;
          }
          if (nav_shutdown_pending_ > 0) {
            --nav_shutdown_pending_;
          }
        });
    }
  }

  void publishStopCommand()
  {
    if (!publish_stop_on_transition_ || !cmd_vel_pub_) {
      return;
    }
    geometry_msgs::msg::Twist stop;
    for (int i = 0; i < stop_publish_repeats_; ++i) {
      cmd_vel_pub_->publish(stop);
      if (stop_publish_interval_sec_ > 0.0 && i + 1 < stop_publish_repeats_) {
        rclcpp::sleep_for(std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(stop_publish_interval_sec_)));
      }
    }
  }

  void publishStatus(const std::string & status)
  {
    std_msgs::msg::String msg;
    msg.data = status;
    status_pub_->publish(msg);
    RCLCPP_INFO(get_logger(), "state=%s", status.c_str());
  }

  State state_{State::STARTING};
  rclcpp::Executor * executor_{nullptr};
  std::shared_ptr<rclcpp::Node> current_module_;
  std::string current_module_name_;

  std::string package_name_{"liu_dine"};
  std::string status_topic_{"/fusion_nav_yellow_point_state_machine/status"};
  std::string cmd_vel_topic_{"/cmd_vel"};
  std::string odom_topic_{"/odom"};
  double line_exit_x_{2.4};
  std::string qr_node_name_{"/qr_approach_reader"};
  std::string qr_result_param_{"last_qr_code_result"};
  double poll_qr_param_hz_{2.0};
  std::string multi_nav_status_topic_{"/multi_point_nav/status"};
  std::string yellow_node_name_{"/single_cetnerline_param_node"};
  std::string yellow_red_trigger_param_{"red_text_trigger.last_trigger"};
  double poll_yellow_red_param_hz_{5.0};
  std::string yolo_targets_topic_{"dnn_node_sample"};
  std::string point_label_{"point"};
  double point_confidence_threshold_{0.7};
  double point_detection_timeout_sec_{0.5};

  bool publish_stop_on_transition_{true};
  int stop_publish_repeats_{3};
  double stop_publish_interval_sec_{0.05};
  double nav_shutdown_timeout_sec_{5.0};

  std::string line_params_file_;
  std::string qr_params_file_;
  std::string multi_nav_params_file_;
  std::string multi_nav_anticlockwise_params_file_;
  std::string multi_nav_clockwise_params_file_;
  std::string selected_multi_nav_params_file_;
  std::string yellow_params_file_;
  std::string after_yellow_line_params_file_;

  std::vector<std::string> nav_lifecycle_manager_services_{
    "/lifecycle_manager_navigation/manage_nodes",
    "/lifecycle_manager_localization/manage_nodes"};
  std::vector<LifecycleClientState> nav_lifecycle_clients_;

  bool qr_param_request_pending_{false};
  bool multi_nav_became_active_{false};
  bool yellow_red_param_request_pending_{false};
  bool latest_point_detected_{false};
  std::string yellow_red_trigger_value_;
  bool nav_shutdown_requests_sent_{false};
  bool nav_shutdown_failed_{false};
  std::size_t nav_shutdown_pending_{0};
  std::chrono::steady_clock::time_point nav_shutdown_started_at_{};
  std::chrono::steady_clock::time_point last_point_seen_at_{};

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr multi_nav_status_sub_;
  rclcpp::Subscription<PerceptionTargets>::SharedPtr yolo_targets_sub_;
  rclcpp::Client<GetParameters>::SharedPtr qr_param_client_;
  rclcpp::Client<GetParameters>::SharedPtr yellow_param_client_;
  rclcpp::TimerBase::SharedPtr qr_poll_timer_;
  rclcpp::TimerBase::SharedPtr yellow_red_poll_timer_;
  rclcpp::TimerBase::SharedPtr nav_shutdown_timer_;
  rclcpp::TimerBase::SharedPtr start_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto state_machine = std::make_shared<OldSixStateMachine>();
  executor->add_node(state_machine);
  state_machine->setExecutor(executor.get());
  executor->spin();

  executor->remove_node(state_machine);
  state_machine.reset();
  rclcpp::shutdown();
  return 0;
}
