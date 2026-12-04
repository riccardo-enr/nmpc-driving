// Fake plant for the launch test: the gtest plant and lane scenario behind ROS
// topics. Publishes odom and steer_angle from start, and reference and
// obstacles only after `reference_delay` s. Holds still until the first cmd,
// so the closed loop starts from the same state as the gtest.

#include <chrono>
#include <cmath>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include "nmpc_driving_msgs/msg/obstacle_predictions.hpp"
#include "nmpc_driving_msgs/msg/reference.hpp"
#include "plant.hpp"
#include "scenario.hpp"

using namespace nmpc_driving;
using namespace nmpc_driving::test;
using ackermann_msgs::msg::AckermannDriveStamped;
using nav_msgs::msg::Odometry;
using nmpc_driving_msgs::msg::ObstaclePredictions;
using nmpc_driving_msgs::msg::Reference;
using std_msgs::msg::Float64;

class FakePlant : public rclcpp::Node {
public:
  FakePlant() : Node("fake_plant"), start_(now()) {
    ref_delay_ = declare_parameter("reference_delay", 0.0);
    cmd_sub_ = create_subscription<AckermannDriveStamped>(
        "cmd", 10, [this](AckermannDriveStamped::ConstSharedPtr m) {
          u_ = {m->drive.acceleration, m->drive.steering_angle_velocity};
          running_ = true;
        });
    odom_pub_ = create_publisher<Odometry>("odom", 1);
    steer_pub_ = create_publisher<Float64>("steer_angle", 1);
    ref_pub_ = create_publisher<Reference>("reference", 1);
    obs_pub_ = create_publisher<ObstaclePredictions>("obstacles", 1);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(params::kDt)),
        [this] { tick(); });
  }

private:
  void tick() {
    if (running_)
      s_ = step(s_, u_, params::kDt);
    const auto stamp = now();

    Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "map";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = s_[kX];
    odom.pose.pose.position.y = s_[kY];
    odom.pose.pose.orientation.z = std::sin(s_[kPsi] / 2);
    odom.pose.pose.orientation.w = std::cos(s_[kPsi] / 2);
    odom.twist.twist.linear.x = s_[kVx];
    odom.twist.twist.linear.y = s_[kVy];
    odom.twist.twist.angular.z = s_[kR];
    odom_pub_->publish(odom);
    steer_pub_->publish(Float64().set__data(s_[kDelta]));

    if ((stamp - start_).seconds() < ref_delay_)
      return;
    Reference ref;
    ref.header = odom.header;
    for (const auto &r : lane_reference(s_)) {
      ref.points.emplace_back();
      ref.points.back().x = r.x;
      ref.points.back().y = r.y;
      ref.points.back().psi = r.psi;
      ref.points.back().v = r.v;
    }
    ref_pub_->publish(ref);

    ObstaclePredictions obs;
    obs.header = odom.header;
    obs.obstacles.emplace_back();
    for (const auto &o : Nmpc::stationary(kObstacle)) {
      obs.obstacles.back().circles.emplace_back();
      obs.obstacles.back().circles.back().x = o.x;
      obs.obstacles.back().circles.back().y = o.y;
      obs.obstacles.back().circles.back().radius = o.radius;
    }
    obs_pub_->publish(obs);
  }

  rclcpp::Time start_;
  double ref_delay_;
  State s_ = kStart;
  Input u_{0.0, 0.0};
  bool running_ = false;
  rclcpp::Subscription<AckermannDriveStamped>::SharedPtr cmd_sub_;
  rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<Float64>::SharedPtr steer_pub_;
  rclcpp::Publisher<Reference>::SharedPtr ref_pub_;
  rclcpp::Publisher<ObstaclePredictions>::SharedPtr obs_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FakePlant>());
  rclcpp::shutdown();
  return 0;
}
