# アーキテクチャと `balancing` 連携仕様

## システム構成図

```mermaid
flowchart TD
    DESC["balancing_description<br/>(URDF/xacro + Mid-360 TF)"] --> RSP["robot_state_publisher"]

    subgraph SIM["Simulation (Gazebo Harmonic)"]
        GZ["gz sim (test_room.sdf)<br/>DiffDrive + GPU LiDAR + IMU"]
        BR["ros_gz_bridge<br/>/clock, /cmd_vel, /odom, /tf, /livox/*"]
        GZ <--> BR
    end

    subgraph REAL["Real Robot (Mid-360 + balancing)"]
        LIVOX["livox_ros_driver2<br/>/livox/lidar, /livox/imu"]
        LIO["3D LIO / Odometry (Planned)<br/>FAST-LIO2 / Point-LIO 等"]
        BCAN["balancing (Raspberry Pi)<br/>twist_mux -> balancing_can -> F446"]
        LIVOX --> LIO
    end

    BR -->|"/livox/lidar/points"| P2L["pointcloud_to_laserscan<br/>(/scan)"]
    LIVOX -->|"/livox/lidar"| P2L
    P2L --> SLAM["slam_toolbox<br/>(map -> odom)"]
    P2L --> NAV2["Nav2 Stack<br/>(/cmd_vel)"]
    SLAM --> NAV2

    NAV2 -->|"Sim: Twist"| BR
    NAV2 -->|"Real: Twist"| TS["twist_stamper<br/>(/autonomous/cmd_vel: TwistStamped)"]
    TS -->|"rmw_zenoh_cpp"| BCAN
```

## TF ツリー

```text
map
 └── odom                                  (Sim: gz DiffDrive / Real: LIO or Wheel+IMU Odometry + slam_toolbox)
      └── base_footprint                   (地上投影原点: Z = 0, 水平)
           └── wheel_axle_link             (wheel_axle_joint: fixed, Z = wheel_radius)
                ├── left_wheel_link        (left_wheel_joint: continuous, axis 0 1 0)
                ├── right_wheel_link       (right_wheel_joint: continuous, axis 0 1 0)
                └── leg_extension_link     (leg_extension_joint: prismatic Z, 可変脚長)
                     └── body_pitch_link   (body_pitch_joint: revolute Y, ピッチ傾き)
                          └── base_link    (body_roll_joint: revolute X, ロール傾き)
                               └── mid360_link       (mid360_mount_joint: fixed)
                                    └── mid360_imu_link (mid360_imu_joint: fixed)
```

- **REP-103 準拠**: `+X` 前方、`+Y` 左、`+Z` 上方。
- シミュレーションでは、車輪軸（`wheel_axle_link`）の水平差動二輪（`gz-sim-diff-drive-system`）の上に、脚高さ（`/sim/leg_extension_cmd`）およびピッチ/ロール角（`/sim/body_pitch_cmd`, `/sim/body_roll_cmd`）を独立して指令できる等価倒立振子モデルを採用しています。これにより、LiDAR の高さ・傾きが変化したときの `pointcloud_to_laserscan` や Nav2 の挙動を検証できます。

## `balancing` リポジトリとのインターフェース契約

`balancing` 側の `raspberry_pi`（`balancing_bringup` / `balancing_can`）と接続する際の前提条件:

1. **RMW**: `RMW_IMPLEMENTATION=rmw_zenoh_cpp`（peer-to-peer、ルーターなし構成に合わせる）。
2. **速度指令契約（`ManualCommandGuard` 準拠）**:
   - `balancing` 側の `twist_mux` は `use_stamped: true` を前提としているため、実機接続時は `twist_stamper` により `geometry_msgs/msg/TwistStamped` として `/autonomous/cmd_vel` へ出力します。
   - `balancing` の `ManualCommandGuard`（`docs/design/pi-manual-mux.md`）の契約に合わせ、以下を満たす必要があります:
     - `header.frame_id`: **`base_link`**
     - 同一ホストのシステム時刻による `header.stamp`（上限 `max_age_ms = 100 ms`、未来時刻・重複/逆順不可、再刻印・タイマー再送禁止）
     - 有効成分は `linear.x` [m/s] と `angular.z` [rad/s] のみ（他の4軸は `0`、すべて有限値）
     - QoS: `reliable / volatile / depth 1`
3. **`balancing` が公開する状態・物理量トピック**:
   - `/robot/status`（F446 状態 `DISARMED/ARMING/BALANCING/FAULT`・操作元・有効性・FAULT ビット）、`/power/status`（F303 電源状態）
   - `/robot/attitude`, `/robot/attitude_rate`, `/robot/yaw_rate`, `/robot/chassis`, `/robot/wheel_state`, `/robot/leg_left`, `/robot/leg_right`, `/robot/control_target`
   - `balancing` 側は `nav_msgs/Odometry` や `sensor_msgs/Imu` を合成配信しないため、3D LIO / Odometry の生成は `balancing_automation` 側（`livox_ros_driver2` + FAST-LIO2 等）が担います。
4. **優先度と安全境界**:
   - 手動操作（`cmd_vel_manual`, priority 100）が自律指令より高優先度となるように `balancing` 側の `twist_mux` に自律入力トピックを追加登録して運用します。
   - 緊急停止、ARM/DISARM、FAULT 状態管理、指令タイムアウト監視、物理的な転倒保護はすべて `balancing`（F446 / F303 / `balancing_can`）側に委ねます。
