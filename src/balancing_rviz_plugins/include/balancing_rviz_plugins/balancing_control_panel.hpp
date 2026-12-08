#ifndef BALANCING_RVIZ_PLUGINS__BALANCING_CONTROL_PANEL_HPP_
#define BALANCING_RVIZ_PLUGINS__BALANCING_CONTROL_PANEL_HPP_

#include <mutex>

#include <QLabel>
#include <QPushButton>
#include <QSlider>
#include <QTimer>

#include <rviz_common/panel.hpp>

#ifndef Q_MOC_RUN
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#endif

class QGroupBox;

namespace balancing_rviz_plugins
{

/**
 * @brief RViz2 Panel for controlling the simulated inverted-pendulum pose,
 *        publishing manual /cmd_vel teleop commands, and displaying telemetry.
 */
class BalancingControlPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit BalancingControlPanel(QWidget * parent = nullptr);
  ~BalancingControlPanel() override = default;

  void onInitialize() override;
  void load(const rviz_common::Config & config) override;
  void save(rviz_common::Config config) const override;

private Q_SLOTS:
  void onPoseSliderChanged();
  void onResetPoseClicked();
  void onSpeedSliderChanged();
  void onDriveTick();
  void onStopClicked();
  void onTelemetryTick();

private:
  QGroupBox * buildPoseGroup();
  QGroupBox * buildTeleopGroup();
  QGroupBox * buildTelemetryGroup();
  void setDriveDirection(double linear_scale, double angular_scale);
  void publishTwist(double linear_x, double angular_z);
  void publishPoseCommands(double leg_m, double pitch_rad, double roll_rad);

  // ROS 2 interface
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr leg_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pitch_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr roll_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;

  // Pose controls
  QSlider * leg_slider_{nullptr};
  QSlider * pitch_slider_{nullptr};
  QSlider * roll_slider_{nullptr};
  QLabel * leg_value_label_{nullptr};
  QLabel * pitch_value_label_{nullptr};
  QLabel * roll_value_label_{nullptr};

  // Teleop controls
  QSlider * linear_speed_slider_{nullptr};
  QSlider * angular_speed_slider_{nullptr};
  QLabel * linear_speed_label_{nullptr};
  QLabel * angular_speed_label_{nullptr};
  QTimer * drive_timer_{nullptr};
  bool driving_active_{false};
  double linear_dir_{0.0};
  double angular_dir_{0.0};

  // Telemetry widgets & state
  QTimer * telemetry_timer_{nullptr};
  QLabel * odom_label_{nullptr};
  QLabel * joint_label_{nullptr};

  struct TelemetrySnapshot
  {
    bool has_odom{false};
    double x{0.0};
    double y{0.0};
    double yaw_deg{0.0};
    double vx{0.0};
    double wz{0.0};

    bool has_joints{false};
    double leg_m{0.0};
    double pitch_deg{0.0};
    double roll_deg{0.0};
  };
  std::mutex telemetry_mutex_;
  TelemetrySnapshot telemetry_;
};

}  // namespace balancing_rviz_plugins

#endif  // BALANCING_RVIZ_PLUGINS__BALANCING_CONTROL_PANEL_HPP_
