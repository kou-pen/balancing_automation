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
 └── odom                      (Sim: gz DiffDrive / Real: LIO or Wheel+IMU Odometry + slam_toolbox)
      └── base_footprint       (地上投影原点: Z = 0)
           └── base_link       (車体基準リンク: nominal wheel_radius + leg_height)
                ├── left_wheel_link   (left_wheel_joint: continuous, axis 0 1 0)
                ├── right_wheel_link  (right_wheel_joint: continuous, axis 0 1 0)
                └── mid360_link       (mid360_mount_joint: fixed)
                     └── mid360_imu_link (mid360_imu_joint: fixed)
```

- **REP-103 準拠**: `+X` 前方、`+Y` 左、`+Z` 上方。
- シミュレーションでは、STM32F446 が実機で担うピッチ倒立安定化を抽象化し、車体ピッチ角は垂直固定の差動二輪（`gz-sim-diff-drive-system`）として Nav2/SLAM を検証します。

## `balancing` リポジトリとのインターフェース契約

`balancing` 側の `raspberry_pi`（`balancing_bringup` / `balancing_can`）と接続する際の前提条件:

1. **RMW**: `RMW_IMPLEMENTATION=rmw_zenoh_cpp`（peer-to-peer、ルーターなし構成に合わせる）。
2. **速度指令型**: `balancing` 側の `twist_mux`（[manual_twist_mux.yaml](../../balancing-bench-operation/raspberry_pi/src/balancing_bringup/config/manual_twist_mux.yaml)）は `use_stamped: true` を前提としているため、実機接続時は `twist_stamper` により `geometry_msgs/msg/TwistStamped` として `/autonomous/cmd_vel` へ出力します。
3. **優先度と安全境界**:
   - 手動操作（`cmd_vel_manual`, priority 100）が自律指令より高優先度となるように `balancing` 側の `twist_mux` に自律入力トピックを追加登録して運用します。
   - 緊急停止、ARM/DISARM、FAULT 状態管理、指令タイムアウト監視、物理的な転倒保護はすべて `balancing`（F446 / F303 / `balancing_can`）側に委ねます。
