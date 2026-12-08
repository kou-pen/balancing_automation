#include "balancing_rviz_plugins/balancing_control_panel.hpp"

#include <cmath>

#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>

namespace balancing_rviz_plugins
{

namespace
{
constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;
}  // namespace

BalancingControlPanel::BalancingControlPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * root_layout = new QVBoxLayout(this);
  root_layout->setSpacing(8);
  root_layout->addWidget(buildPoseGroup());
  root_layout->addWidget(buildTeleopGroup());
  root_layout->addWidget(buildTelemetryGroup());
  root_layout->addStretch(1);
  setLayout(root_layout);

  drive_timer_ = new QTimer(this);
  drive_timer_->setInterval(50);  // 20 Hz while a drive button is held
  connect(drive_timer_, &QTimer::timeout, this, &BalancingControlPanel::onDriveTick);

  telemetry_timer_ = new QTimer(this);
  telemetry_timer_->setInterval(100);  // 10 Hz UI refresh
  connect(telemetry_timer_, &QTimer::timeout, this, &BalancingControlPanel::onTelemetryTick);
  telemetry_timer_->start();
}

QGroupBox * BalancingControlPanel::buildPoseGroup()
{
  auto * group = new QGroupBox("Inverted Pendulum Pose (Sim)", this);
  auto * grid = new QGridLayout(group);

  leg_slider_ = new QSlider(Qt::Horizontal, group);
  leg_slider_->setRange(-80, 120);  // mm -> [-0.08, +0.12] m
  leg_slider_->setValue(0);
  leg_value_label_ = new QLabel("0.000 m", group);
  leg_value_label_->setMinimumWidth(68);
  leg_value_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

  pitch_slider_ = new QSlider(Qt::Horizontal, group);
  pitch_slider_->setRange(-25, 25);  // deg
  pitch_slider_->setValue(0);
  pitch_value_label_ = new QLabel("0 deg", group);
  pitch_value_label_->setMinimumWidth(68);
  pitch_value_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

  roll_slider_ = new QSlider(Qt::Horizontal, group);
  roll_slider_->setRange(-20, 20);  // deg
  roll_slider_->setValue(0);
  roll_value_label_ = new QLabel("0 deg", group);
  roll_value_label_->setMinimumWidth(68);
  roll_value_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

  auto * reset_btn = new QPushButton("Reset Pose", group);

  grid->addWidget(new QLabel("Leg Ext", group), 0, 0);
  grid->addWidget(leg_slider_, 0, 1);
  grid->addWidget(leg_value_label_, 0, 2);

  grid->addWidget(new QLabel("Pitch", group), 1, 0);
  grid->addWidget(pitch_slider_, 1, 1);
  grid->addWidget(pitch_value_label_, 1, 2);

  grid->addWidget(new QLabel("Roll", group), 2, 0);
  grid->addWidget(roll_slider_, 2, 1);
  grid->addWidget(roll_value_label_, 2, 2);

  grid->addWidget(reset_btn, 3, 0, 1, 3);

  connect(leg_slider_, &QSlider::valueChanged, this, &BalancingControlPanel::onPoseSliderChanged);
  connect(pitch_slider_, &QSlider::valueChanged, this, &BalancingControlPanel::onPoseSliderChanged);
  connect(roll_slider_, &QSlider::valueChanged, this, &BalancingControlPanel::onPoseSliderChanged);
  connect(reset_btn, &QPushButton::clicked, this, &BalancingControlPanel::onResetPoseClicked);

  return group;
}

QGroupBox * BalancingControlPanel::buildTeleopGroup()
{
  auto * group = new QGroupBox("Manual Teleop (/cmd_vel)", this);
  auto * layout = new QVBoxLayout(group);

  auto * speed_grid = new QGridLayout();
  linear_speed_slider_ = new QSlider(Qt::Horizontal, group);
  linear_speed_slider_->setRange(5, 100);  // 0.05 .. 1.00 m/s
  linear_speed_slider_->setValue(30);
  linear_speed_label_ = new QLabel("0.30 m/s", group);
  linear_speed_label_->setMinimumWidth(74);
  linear_speed_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

  angular_speed_slider_ = new QSlider(Qt::Horizontal, group);
  angular_speed_slider_->setRange(10, 200);  // 0.10 .. 2.00 rad/s
  angular_speed_slider_->setValue(60);
  angular_speed_label_ = new QLabel("0.60 rad/s", group);
  angular_speed_label_->setMinimumWidth(74);
  angular_speed_label_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);

  speed_grid->addWidget(new QLabel("Lin Vel", group), 0, 0);
  speed_grid->addWidget(linear_speed_slider_, 0, 1);
  speed_grid->addWidget(linear_speed_label_, 0, 2);
  speed_grid->addWidget(new QLabel("Ang Vel", group), 1, 0);
  speed_grid->addWidget(angular_speed_slider_, 1, 1);
  speed_grid->addWidget(angular_speed_label_, 1, 2);
  layout->addLayout(speed_grid);

  auto * pad_grid = new QGridLayout();
  auto * btn_forward = new QPushButton("Forward", group);
  auto * btn_left = new QPushButton("Left", group);
  auto * btn_stop = new QPushButton("STOP", group);
  auto * btn_right = new QPushButton("Right", group);
  auto * btn_backward = new QPushButton("Backward", group);

  btn_stop->setStyleSheet(
    "QPushButton { background-color: #c0392b; color: white; font-weight: bold; }");

  pad_grid->addWidget(btn_forward, 0, 1);
  pad_grid->addWidget(btn_left, 1, 0);
  pad_grid->addWidget(btn_stop, 1, 1);
  pad_grid->addWidget(btn_right, 1, 2);
  pad_grid->addWidget(btn_backward, 2, 1);
  layout->addLayout(pad_grid);

  connect(
    linear_speed_slider_, &QSlider::valueChanged, this,
    &BalancingControlPanel::onSpeedSliderChanged);
  connect(
    angular_speed_slider_, &QSlider::valueChanged, this,
    &BalancingControlPanel::onSpeedSliderChanged);

  auto bind_hold_button = [this](QPushButton * btn, double lin, double ang) {
      connect(btn, &QPushButton::pressed, this, [this, lin, ang]() {
        setDriveDirection(lin, ang);
      });
      connect(btn, &QPushButton::released, this, &BalancingControlPanel::onStopClicked);
    };

  bind_hold_button(btn_forward, 1.0, 0.0);
  bind_hold_button(btn_backward, -1.0, 0.0);
  bind_hold_button(btn_left, 0.0, 1.0);
  bind_hold_button(btn_right, 0.0, -1.0);
  connect(btn_stop, &QPushButton::clicked, this, &BalancingControlPanel::onStopClicked);

  return group;
}

QGroupBox * BalancingControlPanel::buildTelemetryGroup()
{
  auto * group = new QGroupBox("Telemetry", this);
  auto * layout = new QVBoxLayout(group);

  odom_label_ = new QLabel("Odom: waiting for /odom...", group);
  odom_label_->setWordWrap(true);
  joint_label_ = new QLabel("Joints: waiting for /joint_states...", group);
  joint_label_->setWordWrap(true);

  layout->addWidget(odom_label_);
  layout->addWidget(joint_label_);
  return group;
}

void BalancingControlPanel::onInitialize()
{
  auto ros_node_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!ros_node_abstraction) {
    return;
  }
  node_ = ros_node_abstraction->get_raw_node();

  leg_pub_ = node_->create_publisher<std_msgs::msg::Float64>("/sim/leg_extension_cmd", 10);
  pitch_pub_ = node_->create_publisher<std_msgs::msg::Float64>("/sim/body_pitch_cmd", 10);
  roll_pub_ = node_->create_publisher<std_msgs::msg::Float64>("/sim/body_roll_cmd", 10);
  cmd_vel_pub_ = node_->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::SensorDataQoS(),
    [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
      const auto & q = msg->pose.pose.orientation;
      const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
      const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
      const double yaw_deg = std::atan2(siny_cosp, cosy_cosp) * kRadToDeg;

      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      telemetry_.has_odom = true;
      telemetry_.x = msg->pose.pose.position.x;
      telemetry_.y = msg->pose.pose.position.y;
      telemetry_.yaw_deg = yaw_deg;
      telemetry_.vx = msg->twist.twist.linear.x;
      telemetry_.wz = msg->twist.twist.angular.z;
    });

  joint_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(telemetry_mutex_);
      telemetry_.has_joints = true;
      const auto n = std::min(msg->name.size(), msg->position.size());
      for (std::size_t i = 0; i < n; ++i) {
        if (msg->name[i] == "leg_extension_joint") {
          telemetry_.leg_m = msg->position[i];
        } else if (msg->name[i] == "body_pitch_joint") {
          telemetry_.pitch_deg = msg->position[i] * kRadToDeg;
        } else if (msg->name[i] == "body_roll_joint") {
          telemetry_.roll_deg = msg->position[i] * kRadToDeg;
        }
      }
    });
}

void BalancingControlPanel::load(const rviz_common::Config & config)
{
  rviz_common::Panel::load(config);
  int lin_val = 30;
  int ang_val = 60;
  if (config.mapGetInt("linear_speed_pct", &lin_val)) {
    linear_speed_slider_->setValue(lin_val);
  }
  if (config.mapGetInt("angular_speed_pct", &ang_val)) {
    angular_speed_slider_->setValue(ang_val);
  }
}

void BalancingControlPanel::save(rviz_common::Config config) const
{
  rviz_common::Panel::save(config);
  config.mapSetValue("linear_speed_pct", linear_speed_slider_->value());
  config.mapSetValue("angular_speed_pct", angular_speed_slider_->value());
}

void BalancingControlPanel::onPoseSliderChanged()
{
  const double leg_m = static_cast<double>(leg_slider_->value()) * 0.001;
  const double pitch_deg = static_cast<double>(pitch_slider_->value());
  const double roll_deg = static_cast<double>(roll_slider_->value());

  leg_value_label_->setText(QString::number(leg_m, 'f', 3) + " m");
  pitch_value_label_->setText(QString::number(pitch_slider_->value()) + " deg");
  roll_value_label_->setText(QString::number(roll_slider_->value()) + " deg");

  publishPoseCommands(leg_m, pitch_deg * kDegToRad, roll_deg * kDegToRad);
}

void BalancingControlPanel::onResetPoseClicked()
{
  leg_slider_->blockSignals(true);
  pitch_slider_->blockSignals(true);
  roll_slider_->blockSignals(true);
  leg_slider_->setValue(0);
  pitch_slider_->setValue(0);
  roll_slider_->setValue(0);
  leg_slider_->blockSignals(false);
  pitch_slider_->blockSignals(false);
  roll_slider_->blockSignals(false);

  leg_value_label_->setText("0.000 m");
  pitch_value_label_->setText("0 deg");
  roll_value_label_->setText("0 deg");
  publishPoseCommands(0.0, 0.0, 0.0);
}

void BalancingControlPanel::onSpeedSliderChanged()
{
  const double lin = static_cast<double>(linear_speed_slider_->value()) * 0.01;
  const double ang = static_cast<double>(angular_speed_slider_->value()) * 0.01;
  linear_speed_label_->setText(QString::number(lin, 'f', 2) + " m/s");
  angular_speed_label_->setText(QString::number(ang, 'f', 2) + " rad/s");
  Q_EMIT configChanged();
}

void BalancingControlPanel::setDriveDirection(double linear_scale, double angular_scale)
{
  linear_dir_ = linear_scale;
  angular_dir_ = angular_scale;
  driving_active_ = true;
  onDriveTick();
  drive_timer_->start();
}

void BalancingControlPanel::onDriveTick()
{
  if (!driving_active_) {
    return;
  }
  const double lin = static_cast<double>(linear_speed_slider_->value()) * 0.01 * linear_dir_;
  const double ang = static_cast<double>(angular_speed_slider_->value()) * 0.01 * angular_dir_;
  publishTwist(lin, ang);
}

void BalancingControlPanel::onStopClicked()
{
  driving_active_ = false;
  linear_dir_ = 0.0;
  angular_dir_ = 0.0;
  drive_timer_->stop();
  publishTwist(0.0, 0.0);
}

void BalancingControlPanel::publishPoseCommands(double leg_m, double pitch_rad, double roll_rad)
{
  if (!leg_pub_ || !pitch_pub_ || !roll_pub_) {
    return;
  }
  std_msgs::msg::Float64 msg;
  msg.data = leg_m;
  leg_pub_->publish(msg);
  msg.data = pitch_rad;
  pitch_pub_->publish(msg);
  msg.data = roll_rad;
  roll_pub_->publish(msg);
}

void BalancingControlPanel::publishTwist(double linear_x, double angular_z)
{
  if (!cmd_vel_pub_) {
    return;
  }
  geometry_msgs::msg::Twist msg;
  msg.linear.x = linear_x;
  msg.angular.z = angular_z;
  cmd_vel_pub_->publish(msg);
}

void BalancingControlPanel::onTelemetryTick()
{
  TelemetrySnapshot snap;
  {
    std::lock_guard<std::mutex> lock(telemetry_mutex_);
    snap = telemetry_;
  }

  if (snap.has_odom) {
    odom_label_->setText(
      QString("Odom: x=%1 m, y=%2 m, yaw=%3 deg\nVel: vx=%4 m/s, wz=%5 rad/s")
      .arg(snap.x, 0, 'f', 2)
      .arg(snap.y, 0, 'f', 2)
      .arg(snap.yaw_deg, 0, 'f', 1)
      .arg(snap.vx, 0, 'f', 2)
      .arg(snap.wz, 0, 'f', 2));
  }
  if (snap.has_joints) {
    joint_label_->setText(
      QString("Joints: leg=%1 m, pitch=%2 deg, roll=%3 deg")
      .arg(snap.leg_m, 0, 'f', 3)
      .arg(snap.pitch_deg, 0, 'f', 1)
      .arg(snap.roll_deg, 0, 'f', 1));
  }
}

}  // namespace balancing_rviz_plugins

PLUGINLIB_EXPORT_CLASS(balancing_rviz_plugins::BalancingControlPanel, rviz_common::Panel)
