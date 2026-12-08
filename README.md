# balancing_automation

二輪脚バランシングロボット（[balancing](https://github.com/kou-pen/balancing)）に **Livox Mid-360** を搭載し、自律移動（SLAM・自己位置推定・Nav2・Gazebo Harmonic シミュレーション）を行うための **ROS 2 Jazzy** ワークスペースです。

## 責務の境界（`balancing` リポジトリとの分離）

| リポジトリ | 担当範囲 |
|---|---|
| `balancing` | STM32F446（500 Hz 倒立制御・脚制御・安全停止）、STM32F303（電源・保護）、Raspberry Pi（`balancing_can` / `balancing_web` / `twist_mux` / CAN 境界） |
| `balancing_automation`（本リポジトリ） | 機体 URDF/xacro・Mid-360 TF・Gazebo Harmonic シミュレーション・2D/3D SLAM・Nav2 経路追従・`TwistStamped` 自律速度出力 |

> [!IMPORTANT]
> 倒立維持・姿勢安定化・緊急停止・運転許可判定はすべて `balancing`（特に STM32F446）側の責務です。本リポジトリの自律スタックは上位の速度目標（`TwistStamped`）のみを出力し、倒立ループには介在しません。

## パッケージ構成

| パッケージ | 内容 |
|---|---|
| `src/balancing_description` | 機体 URDF/xacro、Mid-360 センサ定義、Gazebo DiffDrive プラグイン、`sw_urdf_exporter` 取込先、RViz 設定 |
| `src/balancing_sim` | Gazebo Harmonic ワールド（`test_room.sdf`）、`ros_gz_bridge` 設定、シミュレーション単体起動 |
| `src/balancing_navigation` | `pointcloud_to_laserscan`、`slam_toolbox`、Nav2 パラメータ、`twist_stamper`（`TwistStamped` 変換） |
| `src/balancing_rviz_plugins` | RViz2 専用パネル（脚長・ピッチ/ロール操作、`/cmd_vel` 手動操作、`/odom`/`/joint_states` テレメトリ表示、`view_robot.rviz` に自動読込） |
| `src/balancing_automation_bringup` | シミュレーション + Nav2 一括起動、実機向け Mid-360 / 自律起動スキャフォールド |

## 依存パッケージのインストール（Ubuntu 24.04 / ROS 2 Jazzy）

```bash
./scripts/install_deps.sh
```

実機で Livox Mid-360 を使う場合は、別途 `livox_ros_driver2`（および 3D LIO を使う場合は FAST-LIO2 / Point-LIO 等）をワークスペースまたはオーバーレイに導入してください。

## ビルドと起動

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 1. URDF / TF の単体確認
```bash
ros2 launch balancing_description description.launch.py rviz:=true
```
※ `xacro` 未導入環境でも `urdf/balancing_static.urdf` に自動フォールバックし、`robot_state_publisher` を起動できます。

### 2. Gazebo Harmonic シミュレーション単体
```bash
ros2 launch balancing_sim sim.launch.py
# GUI なしで起動する場合:
ros2 launch balancing_sim sim.launch.py headless:=true
```

※ VMware (`SVGA3D`) 環境で `gpu_lidar` 点群が空になるのを防ぐため、既定で `software_rendering:=true`（Mesa `llvmpipe`）が有効です。実 GPU 環境では `software_rendering:=false` を指定できます。

シミュレーション中の脚長・車体ピッチ/ロール角の操作例（LiDAR 高さ・傾き変動テスト）:
```bash
ros2 topic pub --once /sim/body_pitch_cmd std_msgs/msg/Float64 "{data: 0.2}"
ros2 topic pub --once /sim/leg_extension_cmd std_msgs/msg/Float64 "{data: 0.08}"
```

### 3. シミュレーション + SLAM + Nav2 一括起動
```bash
ros2 launch balancing_automation_bringup sim_nav.launch.py rviz:=true
```

### 4. 実機向け自律スタック（スキャフォールド）
```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 launch balancing_automation_bringup real_bringup.launch.py
```

## ドキュメント

- [システム構成・TF・balancing 連携仕様](docs/architecture.md)
- [Livox Mid-360 自己位置推定・倒立ピッチ対策設計](docs/mid360_localization_design.md)
- [SolidWorks `.SLDASM` → URDF (`sw_urdf_exporter`) 移行手順](docs/sldasm_to_urdf.md)
