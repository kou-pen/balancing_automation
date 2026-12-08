# SolidWorks `.SLDASM` → URDF (`sw_urdf_exporter`) 移行ガイド

本リポジトリでは、SolidWorks の `sw_urdf_exporter` で出力した URDF・メッシュを **そのまま上書き利用するのではなく**、`balancing_description` のトップレベル xacro ラッパーから参照する構成を採用します。これにより、CAD を再エクスポートしても Mid-360 のマウント・Gazebo プラグイン・TF 名が壊れません。

## 1. SolidWorks 側でのエクスポート前準備

1. **座標系の統一（ROS REP-103）**
   - 出力時の基準座標系は **+X: ロボット前方、+Y: 左、+Z: 上方** に揃えてください。
   - 必要であればアセンブリに ROS 用の基準座標系（`ROS_BASE_FRAME`）を作成し、exporter 側でそれを選びます。
2. **二輪脚（六節リンク機構）の扱い**
   - 実機の脚部は **六節リンクによる閉ループ機構**（`balancing` リポジトリ `docs/design/leg-kinematics.md`）であり、URDF は木構造のみを表現できるため閉リンクをそのまま表現できません。
   - 自律移動（SLAM / Nav2 / Gazebo DiffDrive）用途では、**基準脚長（例: 走行時の固定脚高さ）で固定した車体＋左右脚サブアセンブリを `base_link`（剛体）** とし、**左右ホイールのみを `continuous` ジョイント** としてエクスポートするのが最も安定します。
   - 左右ホイールジョイントの名前は `left_wheel_joint` / `right_wheel_joint`（または取込スクリプトの `--left-wheel-joint` / `--right-wheel-joint` で変換）、回転軸はどちらも `0 1 0`（+Y 軸）に揃えてください。
3. **Mid-360 の扱い**
   - Mid-360 本体を CAD アセンブリに含めても構いませんが、TF（`mid360_link`, `mid360_imu_link`）と Gazebo センサ定義は `urdf/sensors/mid360.urdf.xacro` 側で管理します。
   - CAD 上の Mid-360 取付位置（`base_link` 原点からの `x, y, z, roll, pitch, yaw`）だけ控え、xacro 引数へ反映してください。
4. **軽量化と単位系**
   - 質量特性・慣性テンソルは exporter が自動計算しますが、単位が `kg` / `m` / `kg*m^2` になっているか確認してください（極端に小さい質量・負の対角慣性は Gazebo が不安定になります）。
   - `<collision>` 用の STL はメッシュを粗くするか、xacro 側で単純形状（Box / Cylinder）に置き換えることを推奨します。

## 2. `sw_urdf_exporter` での出力と取り込み

Windows の SolidWorks で `sw_urdf_exporter` から出力したパッケージ一式を Linux 側へコピーし、リポジトリ同梱の取込スクリプト [import_sw_urdf.py](../scripts/import_sw_urdf.py) で検証・変換できます。

```bash
# 例: sw_urdf_exporter の出力先を指定して変換（まずは --dry-run で検査も可能）
python3 scripts/import_sw_urdf.py \
  --input /path/to/sw_urdf_export \
  --base-link base_link \
  --left-wheel-joint left_wheel_joint \
  --right-wheel-joint right_wheel_joint \
  --base-height 0.26
```

このスクリプトは以下を自動で行います:
1. 参照されている `.stl` / `.dae` を `src/balancing_description/meshes/cad/` へコピーし、URI を `package://balancing_description/meshes/cad/<file>` に書き換えます。
2. `base_link` と左右ホイールジョイント（`continuous` / 軸 `0 1 0`）、および全 `<inertial>` の正値（`mass > 0`, `ixx/iyy/izz > 0`）を検証します。
3. `base_footprint` が無ければ `base_footprint -> base_link` の固定ジョイント（高さ `--base-height`）を自動挿入し、`src/balancing_description/urdf/cad/balancing_cad.urdf.xacro` を生成します。

手動で配置・調整する場合も、最終的に `src/balancing_description/meshes/cad/` と `src/balancing_description/urdf/cad/balancing_cad.urdf.xacro` へ格納すれば、`balancing.urdf.xacro`（`use_cad_mesh:=true`）からそのまま利用できます。

## 3. 取込後の検証チェックリスト

```bash
# 1. xacro 展開と URDF 構文チェック
xacro src/balancing_description/urdf/balancing.urdf.xacro use_cad_mesh:=true > /tmp/balancing_cad_check.urdf
check_urdf /tmp/balancing_cad_check.urdf

# 2. RViz で TF とメッシュ・ホイール回転方向を目視確認
ros2 launch balancing_description description.launch.py use_cad_mesh:=true rviz:=true
```

- [ ] `base_footprint` が接地高さ（Z=0）にあること
- [ ] `left_wheel_joint` / `right_wheel_joint` を正方向に回したとき、右ねじの法則で機体が `+X` 方向へ進む向き（軸 `0 1 0`）になっていること
- [ ] `mid360_link` の位置・向きが実機 CAD と一致していること
- [ ] すべての `<inertial>` の `mass > 0` かつ対角慣性 `ixx, iyy, izz > 0` であること
