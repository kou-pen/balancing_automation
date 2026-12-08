# Livox Mid-360 自己位置推定・倒立ピッチ対策設計

二輪脚バランシングロボットは加減速・外乱応答時に車体（`base_link`）のピッチ角が動的に変動するため、一般的な差動二輪ロボットと同じ 2D LiDAR 構成だけでは地図生成・障害物検出が不安定になります。本ドキュメントでは、シミュレーション段階から実機（Mid-360 + `balancing`）への段階的な自己位置推定構成を定義します。

## 1. 倒立ピッチによる課題と `base_footprint` 投影

車体がピッチ角 $\theta$ だけ前傾すると、`base_link` に固定された LiDAR 座標系も同時に傾きます。

- **床面誤検出 / 障害物抜け**: 2D スキャン面（`z` スライス）を `base_link` 基準で作ると、前傾時に前方の床面を障害物と誤認したり、背の低い障害物を頭上へ見落としたりします。
- **2D Scan Matching の破綻**: 点群が水平面から外れると `slam_toolbox` 等の 2D スキャンマッチングが距離歪みを起こします。

そのため、`balancing_navigation` の [pointcloud_to_laserscan.yaml](../src/balancing_navigation/config/pointcloud_to_laserscan.yaml) では `target_frame: base_footprint`（水平接地フレーム）を指定し、地面基準の高さ範囲（`min_height: 0.15 m` ～ `max_height: 1.20 m`）で 2D `/scan` を切り出す設計にしています。

> [!IMPORTANT]
> `target_frame: base_footprint` が正しく水平を保つには、実機上で `base_footprint -> base_link` の TF に機体の実ピッチ・ロール角（または 3D LIO 由来の姿勢）が反映されている必要があります。

## 2. 段階的な自己位置推定アーキテクチャ

### Stage 1: シミュレーション・初期結合（現在実装済み）
- **オドメトリ**: Gazebo `DiffDrive` が `odom -> base_footprint` を配信（実機初期試験時は車輪速＋IMU による簡易姿勢補正も可）。
- **SLAM**: `pointcloud_to_laserscan`（`/livox/lidar/points` → `/scan`）＋ `slam_toolbox`（`map -> odom`）。

### Stage 2: 実機向け 3D LIO 構成（FAST-LIO2 / Point-LIO）

実機では Mid-360 の 3D 点群（非反復スキャン）と内蔵 200 Hz IMU を融合する **3D LiDAR-Inertial Odometry (LIO)** を主軸にします。

```mermaid
flowchart LR
    M360["livox_ros_driver2<br/>/livox/lidar (CustomMsg, 10 Hz)<br/>/livox/imu (200 Hz)"] --> LIO["FAST-LIO2 / Point-LIO<br/>6-DoF Odometry"]
    LIO -->|"6-DoF Pose (x,y,z,r,p,y)"| TF_SPLIT["TF 平面分解ノード (Planned)<br/>odom -> base_footprint (x,y,yaw)<br/>base_footprint -> base_link (z,roll,pitch)"]
    M360 -->|"/livox/lidar (PointCloud2)"| P2L["pointcloud_to_laserscan<br/>(target_frame: base_footprint)"]
    TF_SPLIT --> P2L
    P2L -->|"/scan"| NAV["slam_toolbox / Nav2<br/>(2D Costmap & Map)"]
```

1. **ドライバ設定**: `livox_ros_driver2` で `xfer_format: 1`（Livox `CustomMsg`）を使用すると FAST-LIO2 と直接接続できます（`pointcloud_to_laserscan` 併用の場合は `PointCloud2` も同時配信または変換します）。
2. **6-DoF から 2D Nav2 への橋渡し**:
   - LIO が出力する 6-DoF 姿勢をそのまま `odom -> base_footprint` に流すと `base_footprint` が傾き、Nav2 コストマップと不整合になります。
   - **平面成分 `(x, y, yaw)` を `odom -> base_footprint`**、**姿勢傾き・車高成分 `(z, roll, pitch)` を `base_footprint -> base_link`** に分離して TF 配信することで、倒立中のピッチ揺れを吸収しつつ水平な 2D コストマップを維持できます。
3. **既存 `balancing` トピックとの使い分け**:
   - `balancing` 側が配信する `/robot/attitude` や `/robot/wheel_state` は、主に状態監視・LIO 初期化補助・スリップ検知のクロスチェックに利用し、倒立ループの内部状態には直接干渉しません。

## 3. Mid-360 搭載・キャリブレーション上の注意点

- **視野角と死角**: Mid-360 は水平 360°、垂直 -7° ～ +52° のドーム型視野を持ち、近距離（約 0.1〜0.2 m 以内）は検出不安定になります。配線・アンテナ・脚リンクの張り出しが FOV を遮らない位置（機体上部または前寄り上部）へ搭載してください。
- **外部パラメータ（Extrinsics）**: CAD 確定後、`balancing.urdf.xacro` の `mid360_x/y/z/roll/pitch/yaw` を実機寸法に合わせ、特に IMU-to-LiDAR の軸向きと車体前方 `+X` の一致（REP-103）を実測確認してください。

## 4. 自律指令の安全ゲート設計（`balancing` 連携）

`balancing` 側の安全設計に合わせるため、自律走行時は以下の条件を前提とします。

1. `balancing` の `twist_mux` 側で手動指令（`cmd_vel_manual`, priority 100）を自律指令（例: `/autonomous/cmd_vel`, priority 50）より高優先度にし、コントローラ操作で即座に上書き可能にする。
2. 自律ノード側は `/robot/status` の `fresh == true` かつ `BALANCING` 状態である場合のみ走行指令を有効化し、DISARM/FAULT 時はナビゲーション目標を中断する（計画中）。
3. `twist_stamper` は `frame_id: base_link`・`100 ms` 以内の鮮度・`linear.x` / `angular.z` のみ非ゼロで出力し、`ManualCommandGuard` 契約を満たす。
