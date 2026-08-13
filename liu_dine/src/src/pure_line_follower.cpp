// /*
//  * p_priority_line_follower
//  *
//  * 功能说明:
//  * - 订阅 YOLO/AI 感知结果话题，默认 dnn_node_sample。
//  * - 默认启用 P 点优先: 同一帧有有效 P 时，使用面积最大的 P 框中心做 PID 控制。
//  * - 没有有效 P 时，回退到原 pure_line_follower 的 point 巡线逻辑。
//  * - P 标签、point 标签、置信度阈值、是否启用 P 优先均可由 YAML 控制。
//  */

// #include <algorithm>
// #include <chrono>
// #include <cmath>
// #include <functional>
// #include <memory>
// #include <string>

// #include "ai_msgs/msg/perception_targets.hpp"
// #include "geometry_msgs/msg/twist.hpp"
// #include "rclcpp/rclcpp.hpp"

// namespace
// {
// geometry_msgs::msg::Twist makeStoppedTwist()
// {
//   geometry_msgs::msg::Twist twist;
//   twist.linear.x = 0.0;
//   twist.angular.z = 0.0;
//   return twist;
// }
// }  // namespace

// class PPriorityLineFollower : public rclcpp::Node
// {
// public:
//   PPriorityLineFollower()
//   : Node("p_priority_line_follower")
//   {
//     loadParameters();

//     cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
//     target_sub_ = create_subscription<ai_msgs::msg::PerceptionTargets>(
//       input_topic_,
//       10,
//       std::bind(&PPriorityLineFollower::targetCallback, this, std::placeholders::_1));
//     const auto publish_period = std::chrono::duration<double>(1.0 / cmd_vel_publish_hz_);
//     cmd_timer_ = create_wall_timer(
//       std::chrono::duration_cast<std::chrono::nanoseconds>(publish_period),
//       std::bind(&PPriorityLineFollower::cmdTimerCallback, this));

//     RCLCPP_INFO(
//       get_logger(),
//       "p_priority_line_follower started: input_topic=%s cmd_vel_topic=%s image_width=%d "
//       "publish_hz=%.1f p_priority=%s p_label=%s point_label=%s",
//       input_topic_.c_str(),
//       cmd_vel_topic_.c_str(),
//       image_width_,
//       cmd_vel_publish_hz_,
//       enable_p_priority_ ? "true" : "false",
//       p_label_.c_str(),
//       point_label_.c_str());
//   }

// private:
//   struct FollowTarget
//   {
//     int center_x{0};
//     int center_y{0};
//     int area{0};
//     float confidence{0.0F};
//     std::string label;
//   };

//   void loadParameters()
//   {
//     input_topic_ = declare_parameter<std::string>("input_topic", input_topic_);
//     cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", cmd_vel_topic_);
//     image_width_ = std::max(1, static_cast<int>(declare_parameter<int>("image_width", image_width_)));
//     confidence_threshold_ = declare_parameter<double>("confidence_threshold", confidence_threshold_);
//     point_label_ = declare_parameter<std::string>("point_label", point_label_);
//     point_confidence_threshold_ =
//       declare_parameter<double>("point_confidence_threshold", confidence_threshold_);
//     enable_p_priority_ = declare_parameter<bool>("enable_p_priority", enable_p_priority_);
//     p_label_ = declare_parameter<std::string>("p_label", p_label_);
//     p_confidence_threshold_ =
//       declare_parameter<double>("p_confidence_threshold", p_confidence_threshold_);
//     linear_speed_ = std::max(0.0, declare_parameter<double>("linear_speed", linear_speed_));
//     angular_ratio_ = std::max(0.0, declare_parameter<double>("angular_ratio", angular_ratio_));
//     max_angular_velocity_ = std::max(
//       0.0, declare_parameter<double>("max_angular_velocity", max_angular_velocity_));
//     cmd_vel_publish_hz_ = std::max(1.0, declare_parameter<double>("cmd_vel_publish_hz", cmd_vel_publish_hz_));
//     dead_zone_px_ = std::max(0, static_cast<int>(declare_parameter<int>("dead_zone_px", dead_zone_px_)));
//     kp_ = declare_parameter<double>("Kp", kp_);
//     ki_ = declare_parameter<double>("Ki", ki_);
//     kd_ = declare_parameter<double>("Kd", kd_);
//     stop_on_lost_ = declare_parameter<bool>("stop_on_lost", stop_on_lost_);
//   }

//   void targetCallback(const ai_msgs::msg::PerceptionTargets::SharedPtr msg)
//   {
//     FollowTarget best_p;
//     FollowTarget best_point;
//     bool found_p = false;
//     bool found_point = false;

//     for (const auto &target : msg->targets) {
//       if (target.rois.empty()) {
//         continue;
//       }

//       const auto &roi = target.rois.front();
//       const auto &rect = roi.rect;
//       const int center_x = rect.x_offset + rect.width / 2;
//       const int center_y = rect.y_offset + rect.height / 2;
//       const int area = static_cast<int>(rect.width) * static_cast<int>(rect.height);

//       if (enable_p_priority_ && target.type == p_label_) {
//         if (roi.confidence <= p_confidence_threshold_) {
//           continue;
//         }
//         if (!found_p || area > best_p.area) {
//           best_p.center_x = center_x;
//           best_p.center_y = center_y;
//           best_p.area = area;
//           best_p.confidence = roi.confidence;
//           best_p.label = target.type;
//           found_p = true;
//         }
//         continue;
//       }

//       if (target.type == point_label_) {
//         if (roi.confidence <= point_confidence_threshold_) {
//           continue;
//         }
//         if (!found_point || center_y < best_point.center_y) {
//           best_point.center_x = center_x;
//           best_point.center_y = center_y;
//           best_point.area = area;
//           best_point.confidence = roi.confidence;
//           best_point.label = target.type;
//           found_point = true;
//         }
//       }
//     }

//     if (found_p) {
//       latest_target_ = best_p;
//       has_latest_target_ = true;
//       return;
//     }

//     if (found_point) {
//       latest_target_ = best_point;
//       has_latest_target_ = true;
//       return;
//     }

//     has_latest_target_ = false;
//   }

//   void cmdTimerCallback()
//   {
//     if (!has_latest_target_) {
//       handleLostTarget();
//       return;
//     }

//     publishLineCommand(latest_target_);
//   }

//   void handleLostTarget()
//   {
//     resetPid();
//     if (stop_on_lost_) {
//       cmd_vel_pub_->publish(makeStoppedTwist());
//     }

//     RCLCPP_WARN_THROTTLE(
//       get_logger(),
//       *get_clock(),
//       1000,
//       "no valid %s/%s target; %s",
//       enable_p_priority_ ? p_label_.c_str() : "",
//       point_label_.c_str(),
//       stop_on_lost_ ? "publishing stop" : "keeping previous command");
//   }

//   void publishLineCommand(const FollowTarget &target)
//   {
//     const double image_center_x = static_cast<double>(image_width_) / 2.0;
//     double error_px = image_center_x - static_cast<double>(target.center_x);
//     if (std::abs(error_px) < static_cast<double>(dead_zone_px_)) {
//       error_px = 0.0;
//     }

//     const double pid_error = angular_ratio_ * error_px / std::max(1.0, image_center_x);
//     const rclcpp::Time now = get_clock()->now();
//     double dt = pid_initialized_ ? (now - last_time_).seconds() : 0.05;
//     if (dt <= 1e-6) {
//       dt = 0.05;
//     }

//     error_sum_ += pid_error * dt;
//     const double error_diff = pid_initialized_ ? (pid_error - last_error_) / dt : 0.0;
//     const double output = kp_ * pid_error + ki_ * error_sum_ + kd_ * error_diff;
//     const double angular_z = std::clamp(output, -max_angular_velocity_, max_angular_velocity_);

//     last_error_ = pid_error;
//     last_time_ = now;
//     pid_initialized_ = true;

//     geometry_msgs::msg::Twist twist;
//     twist.linear.x = linear_speed_;
//     twist.angular.z = angular_z;
//     cmd_vel_pub_->publish(twist);

//     RCLCPP_INFO_THROTTLE(
//       get_logger(),
//       *get_clock(),
//       500,
//       "line follow: target=%s center=(%d,%d) area=%d conf=%.2f error_px=%.1f "
//       "pid=%.3f linear=%.2f angular=%.2f",
//       target.label.c_str(),
//       target.center_x,
//       target.center_y,
//       target.area,
//       target.confidence,
//       error_px,
//       pid_error,
//       twist.linear.x,
//       twist.angular.z);
//   }

//   void resetPid()
//   {
//     last_error_ = 0.0;
//     error_sum_ = 0.0;
//     pid_initialized_ = false;
//   }

//   std::string input_topic_{"dnn_node_sample"};
//   std::string cmd_vel_topic_{"/cmd_vel"};
//   int image_width_{640};
//   double confidence_threshold_{0.7};
//   std::string point_label_{"point"};
//   double point_confidence_threshold_{0.7};
//   bool enable_p_priority_{true};
//   std::string p_label_{"P"};
//   double p_confidence_threshold_{0.7};
//   double linear_speed_{0.6};
//   double angular_ratio_{0.8};
//   double max_angular_velocity_{0.8};
//   double cmd_vel_publish_hz_{20.0};
//   int dead_zone_px_{30};
//   double kp_{0.8};
//   double ki_{0.0};
//   double kd_{0.7};
//   bool stop_on_lost_{true};

//   double last_error_{0.0};
//   double error_sum_{0.0};
//   rclcpp::Time last_time_{0, 0, RCL_ROS_TIME};
//   bool pid_initialized_{false};
//   FollowTarget latest_target_;
//   bool has_latest_target_{false};

//   rclcpp::Subscription<ai_msgs::msg::PerceptionTargets>::SharedPtr target_sub_;
//   rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
//   rclcpp::TimerBase::SharedPtr cmd_timer_;
// };

// int main(int argc, char **argv)
// {
//   rclcpp::init(argc, argv);
//   rclcpp::spin(std::make_shared<PPriorityLineFollower>());
//   rclcpp::shutdown();
//   return 0;
// }



/*
 * pure_line_follower
 *
 * 功能说明:
 * - 在原 P 优先巡线里集成 x5go.cpp 的 tong 视觉避障逻辑。
 * - 正常巡线沿用 P 优先: 有有效 P 时跟 P，没有 P 时跟最上方 point。
 * - 检测到有效 tong 障碍物后，内部切换为避障 -> 安全缓冲 -> 返航回线。
 */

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
geometry_msgs::msg::Twist makeStoppedTwist()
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
  PPriorityLineFollower()
  : Node("p_priority_line_follower")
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
      cmd_vel_pub_->publish(makeStoppedTwist());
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

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PPriorityLineFollower>());
  rclcpp::shutdown();
  return 0;
}
