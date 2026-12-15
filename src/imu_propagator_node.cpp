#include "imu_propagator.hpp"
#include <rclcpp/rclcpp.hpp>
#include <fast_lio/msg/lio_state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace propagation {
using Lio = fast_lio::msg::LioState;
using Imu = sensor_msgs::msg::Imu;
using Odom = nav_msgs::msg::Odometry;
template<class T> Vec vec(const T& v) { return {v.x, v.y, v.z}; }
template<class T> void assign(T& out, const Vec& v) {
  out.x = v.x(); out.y = v.y(); out.z = v.z();
}

class Node : public rclcpp::Node {
 public:
  Node() : rclcpp::Node("imu_propagator"),
      filter_(declare_parameter("imu_propagation.use_acc_integration", true),
              declare_parameter("imu_propagation.max_propagation_s", .25),
              declare_parameter("imu_propagation.max_imu_gap_s", .03),
              declare_parameter("imu_propagation.imu_buffer_duration_s", 1.)) {
    if (declare_parameter("common.time_sync_en", false))
      throw std::invalid_argument("Online time sync unsupported for IMU propagation");
    offset_ = rclcpp::Duration::from_seconds(
        declare_parameter("common.time_offset_lidar_to_imu", 0.)).nanoseconds();
    output_ = create_publisher<Odom>("/fast_lio/imu_odometry", rclcpp::SensorDataQoS().keep_last(1));
    corrections_ = create_subscription<Lio>("/fast_lio/state", rclcpp::QoS(10).reliable(),
        [this](Lio::ConstSharedPtr msg) {
          const auto& q = msg->orientation;
          if (msg->header.frame_id.empty() || msg->child_frame_id.empty()) return;
          if (filter_.correct({rclcpp::Time(msg->header.stamp).nanoseconds(),
                Quat(q.w,q.x,q.y,q.z), vec(msg->position), vec(msg->velocity_world),
                vec(msg->gyro_bias), vec(msg->accel_bias), vec(msg->gravity_world),
                msg->acceleration_scale})) {
            world_ = msg->header.frame_id;
            body_ = msg->child_frame_id;
          }
        });
    imu_ = create_subscription<Imu>(declare_parameter<std::string>("common.imu_topic", "/livox/imu"),
        rclcpp::SensorDataQoS().keep_last(200), [this](Imu::ConstSharedPtr msg) {
          const auto t = rclcpp::Time(msg->header.stamp).nanoseconds() - offset_;
          const Vec gyro = vec(msg->angular_velocity);
          if (!filter_.push({t, gyro, vec(msg->linear_acceleration)})) return;
          const auto& s = filter_.state();
          Odom out;
          out.header.frame_id = world_;
          out.header.stamp = rclcpp::Time(s.t);
          out.child_frame_id = body_;
          assign(out.pose.pose.position, s.p);
          assign(out.pose.pose.orientation, s.q.vec());
          out.pose.pose.orientation.w = s.q.w();
          assign(out.twist.twist.linear, s.q.conjugate()*s.v);
          assign(out.twist.twist.angular, gyro-s.bg);
          output_->publish(out);
        });
  }
 private:
  Propagator filter_;
  Stamp offset_;
  std::string world_, body_;
  rclcpp::Publisher<Odom>::SharedPtr output_;
  rclcpp::Subscription<Lio>::SharedPtr corrections_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
};
}  // namespace propagation

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<propagation::Node>());
  rclcpp::shutdown();
}
