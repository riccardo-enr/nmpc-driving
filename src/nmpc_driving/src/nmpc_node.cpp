// ROS 2 wrapper around Nmpc::solve: one RTI step per timer tick (period dt).
//
// sub odom         nav_msgs/Odometry                 X, Y, psi; vx, vy, r (body)
// sub steer_angle  std_msgs/Float64                  measured road-wheel angle
// sub reference    nmpc_driving_msgs/Reference       horizon + 1 points, point 0
//                                                    at header.stamp (same clock
//                                                    as odom); resampled to the
//                                                    odom stamp (#21)
// sub obstacles    nmpc_driving_msgs/ObstaclePredictions (optional), circle 0
//                                                    at header.stamp; resampled
//                                                    to the odom stamp (#23)
// pub cmd          ackermann_msgs/AckermannDriveStamped  acceleration,
//                                                        steering_angle_velocity

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include "nmpc_driving/nmpc.hpp"
#include "nmpc_driving_msgs/msg/obstacle_predictions.hpp"
#include "nmpc_driving_msgs/msg/reference.hpp"
#include "vehicle_params.hpp"

namespace nmpc_driving {

constexpr double kMaxRefAge = 0.5; // s, older: a clock mismatch, not latency

using ackermann_msgs::msg::AckermannDriveStamped;
using nav_msgs::msg::Odometry;
using nmpc_driving_msgs::msg::ObstaclePredictions;
using nmpc_driving_msgs::msg::Reference;
using std_msgs::msg::Float64;

class NmpcNode : public rclcpp::Node {
public:
  NmpcNode() : Node("nmpc_node") {
    const auto qos = rclcpp::QoS(1); // latest value only
    odom_sub_ = create_subscription<Odometry>(
        "odom", qos, [this](Odometry::ConstSharedPtr m) {
          odom_ = m;
          odom_rx_ = now();
        });
    steer_sub_ = create_subscription<Float64>(
        "steer_angle", qos, [this](Float64::ConstSharedPtr m) { steer_ = m; });
    ref_sub_ = create_subscription<Reference>(
        "reference", qos, [this](Reference::ConstSharedPtr m) {
          ref_ = m;
          ref_rx_ = now();
        });
    obs_sub_ = create_subscription<ObstaclePredictions>(
        "obstacles", qos,
        [this](ObstaclePredictions::ConstSharedPtr m) {
          obs_ = m;
          obs_rx_ = now();
        });
    // one TICK line per solve (#23): input ages, x0, ref[0], obstacle 0, u
    log_ticks_ = declare_parameter("log_ticks", false);
    cmd_pub_ = create_publisher<AckermannDriveStamped>("cmd", 10);
    timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(params::kDt)),
        [this] { tick(); });
  }

private:
  void tick() {
    if (!odom_ || !steer_ || !ref_)
      return; // nothing is published before every input has arrived

    const auto &p = odom_->pose.pose;
    const auto &q = p.orientation;
    const auto &tw = odom_->twist.twist;
    const State x0{p.position.x,
                   p.position.y,
                   std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                              1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
                   tw.linear.x,
                   tw.linear.y,
                   tw.angular.z,
                   steer_->data};

    std::vector<RefPoint> ref;
    ref.reserve(ref_->points.size());
    for (const auto &pt : ref_->points)
      ref.push_back({pt.x, pt.y, pt.psi, pt.v});
    // age of the reference at the state's time; an unstamped reference
    // (stamp 0) or one from another clock is used as is
    const rclcpp::Time ref_stamp(ref_->header.stamp, RCL_ROS_TIME);
    const rclcpp::Time odom_stamp(odom_->header.stamp, RCL_ROS_TIME);
    const double age = (odom_stamp - ref_stamp).seconds();
    if (ref_stamp.nanoseconds() > 0 && age > 0.0 && age < kMaxRefAge)
      ref = shift_reference(ref, age, params::kDt);

    std::vector<ObstaclePrediction> obstacles;
    if (obs_) {
      const rclcpp::Time obs_stamp(obs_->header.stamp, RCL_ROS_TIME);
      const double obs_age = (odom_stamp - obs_stamp).seconds();
      const bool shift =
          obs_stamp.nanoseconds() > 0 && obs_age > 0.0 && obs_age < kMaxRefAge;
      for (const auto &o : obs_->obstacles) {
        ObstaclePrediction pred;
        pred.reserve(o.circles.size());
        for (const auto &c : o.circles)
          pred.push_back({c.x, c.y, c.radius});
        obstacles.push_back(
            shift ? shift_prediction(pred, obs_age, params::kDt) : pred);
      }
    }

    Input u;
    try {
      u = mpc_.solve(x0, ref, obstacles);
    } catch (const std::invalid_argument &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "skipping solve, publishing nothing: %s",
                           e.what());
      return;
    }
    if (mpc_.status() != 0)
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                           "acados status %d, publishing the RTI output anyway",
                           mpc_.status());

    const auto t = now();
    if (log_ticks_) {
      const auto rx = [&t](const rclcpp::Time &r) {
        return r.nanoseconds() > 0 ? (t - r).seconds() : NAN;
      };
      const double ox = obstacles.empty() ? NAN : obstacles[0][0].x;
      const double oy = obstacles.empty() ? NAN : obstacles[0][0].y;
      RCLCPP_INFO(get_logger(),
                  "TICK t=%.3f ref_age=%.4f odom_rx=%.4f ref_rx=%.4f "
                  "obs_rx=%.4f x=%.3f y=%.3f psi=%.4f vx=%.3f delta=%.4f "
                  "ref0_x=%.3f ref0_y=%.3f obs0_x=%.3f obs0_y=%.3f "
                  "accel=%.3f steer_rate=%.4f status=%d",
                  t.seconds(), age, rx(odom_rx_), rx(ref_rx_), rx(obs_rx_),
                  x0[kX], x0[kY], x0[kPsi], x0[kVx], x0[kDelta], ref[0].x,
                  ref[0].y, ox, oy, u.accel, u.steer_rate, mpc_.status());
    }

    AckermannDriveStamped cmd;
    cmd.header.stamp = t;
    cmd.header.frame_id = odom_->child_frame_id;
    cmd.drive.acceleration = static_cast<float>(u.accel);
    cmd.drive.steering_angle_velocity = static_cast<float>(u.steer_rate);
    cmd_pub_->publish(cmd);
  }

  Nmpc mpc_;
  Odometry::ConstSharedPtr odom_;
  Float64::ConstSharedPtr steer_;
  Reference::ConstSharedPtr ref_;
  ObstaclePredictions::ConstSharedPtr obs_;
  rclcpp::Time odom_rx_, ref_rx_, obs_rx_; // wall time of arrival
  bool log_ticks_ = false;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<Float64>::SharedPtr steer_sub_;
  rclcpp::Subscription<Reference>::SharedPtr ref_sub_;
  rclcpp::Subscription<ObstaclePredictions>::SharedPtr obs_sub_;
  rclcpp::Publisher<AckermannDriveStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace nmpc_driving

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nmpc_driving::NmpcNode>());
  rclcpp::shutdown();
  return 0;
}
