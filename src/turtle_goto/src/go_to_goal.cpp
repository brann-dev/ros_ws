// go_to_goal.cpp
// A "go-to-goal" controller for a turtlesim turtle.
//
// The idea (this is real mobile-robot navigation, in miniature):
//   1. SUBSCRIBE to the turtle's pose  -> we always know where it is.
//   2. Each control tick, compute:
//        - distance to the goal
//        - the heading (angle) toward the goal
//   3. PUBLISH a velocity command (Twist) that:
//        - turns the turtle to face the goal (angular velocity)
//        - drives it forward (linear velocity)
//   4. When close enough, stop.
//
// This is a "proportional controller" (the P in PID): command =
// gain * error. The bigger the error, the harder we correct.

#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "turtlesim/msg/pose.hpp"

using namespace std::chrono_literals;

class GoToGoal : public rclcpp::Node
{
public:
  GoToGoal()
  : Node("go_to_goal")
  {
    // --- Parameters: the goal point, settable from the command line ---
    // e.g. --ros-args -p goal_x:=2.0 -p goal_y:=9.0
    goal_x_ = this->declare_parameter<double>("goal_x", 8.0);
    goal_y_ = this->declare_parameter<double>("goal_y", 8.0);

    // --- Publisher: send velocity commands to the turtle ---
    // The turtle (turtlesim node) subscribes to /turtle1/cmd_vel.
    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "/turtle1/cmd_vel", 10);

    // --- Subscriber: receive the turtle's current pose ---
    // turtlesim publishes the turtle's position on /turtle1/pose.
    // Every time a Pose arrives, poseCallback() runs.
    pose_sub_ = this->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", 10,
      std::bind(&GoToGoal::poseCallback, this, std::placeholders::_1));

    // --- Timer: run the control loop at 10 Hz (every 100 ms) ---
    // Decoupling control from the pose rate is good practice.
    control_timer_ = this->create_wall_timer(
      100ms, std::bind(&GoToGoal::controlLoop, this));

    RCLCPP_INFO(this->get_logger(),
      "go_to_goal started. Driving toward (%.2f, %.2f).", goal_x_, goal_y_);
  }

private:
  // Called automatically whenever a new pose arrives. Just cache it.
  void poseCallback(const turtlesim::msg::Pose::SharedPtr msg)
  {
    current_ = *msg;
    have_pose_ = true;
  }

  // The control loop: decide what velocity to command, then publish it.
  void controlLoop()
  {
    if (!have_pose_) {
      return;  // haven't heard from the turtle yet; nothing to do
    }

    // Vector from the turtle to the goal.
    const double dx = goal_x_ - current_.x;
    const double dy = goal_y_ - current_.y;
    const double distance = std::sqrt(dx * dx + dy * dy);

    geometry_msgs::msg::Twist cmd;  // defaults to all-zero (stopped)

    // Are we there yet?
    if (distance < kDistanceTolerance) {
      cmd_pub_->publish(cmd);  // publish zero velocity => stop
      if (!reached_) {
        RCLCPP_INFO(this->get_logger(), "Goal reached. Stopping.");
        reached_ = true;
      }
      return;
    }
    reached_ = false;

    // Desired heading: the angle of the (dx, dy) vector.
    const double target_heading = std::atan2(dy, dx);

    // Heading error, normalized to [-pi, pi] so we always turn the short way.
    double heading_error = target_heading - current_.theta;
    while (heading_error > M_PI)  heading_error -= 2.0 * M_PI;
    while (heading_error < -M_PI) heading_error += 2.0 * M_PI;

    // Proportional control:
    //   - turn proportional to how far off our heading is
    //   - drive forward proportional to distance, but only once we're
    //     roughly facing the goal (don't drive while spinning wildly)
    cmd.angular.z = kAngularGain * heading_error;

    if (std::abs(heading_error) < 0.5) {  // ~28 degrees
      cmd.linear.x = std::min(kLinearGain * distance, kMaxLinearSpeed);
    } else {
      cmd.linear.x = 0.0;  // turn in place first
    }

    cmd_pub_->publish(cmd);
  }

  // --- Tunable constants ---
  static constexpr double kDistanceTolerance = 0.1;  // "close enough" radius
  static constexpr double kLinearGain        = 1.5;
  static constexpr double kAngularGain        = 6.0;
  static constexpr double kMaxLinearSpeed     = 2.0;

  // --- State ---
  double goal_x_{};
  double goal_y_{};
  bool have_pose_{false};
  bool reached_{false};
  turtlesim::msg::Pose current_{};

  // --- ROS entities ---
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr pose_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);              // start the ROS client library
  rclcpp::spin(std::make_shared<GoToGoal>());  // run callbacks until Ctrl-C
  rclcpp::shutdown();                    // clean up
  return 0;
}
