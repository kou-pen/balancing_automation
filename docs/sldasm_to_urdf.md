# SolidWorks `.SLDASM` → URDF (`sw_urdf_exporter`) 移行ガイド

本リポジトリでは、SolidWorks の `sw_urdf_exporter` で出力した URDF・メッシュを **そのまま上書き利用するのではなく**、`balancing_description` のトップレベル xacro ラッパーから参照する構成を採用します。これにより、CAD を再エクスポートしても Mid-360 のマウント・Gazebo プラグイン・TF 名が壊れません。

## 1. SolidWorks 側でのエクスポート前準備

1. **座標系の統一（ROS REP-103）**
   - 出力時の基準座標系は **+X: ロボット前方、+Y: 左、+Z: 上方** に揃えてください。
   - 必要であればアセンブリに ROS 用の基準座標系（`ROS_BASE_FRAME`）を作成し、exporter 側でそれを選びます。
2. **二輪脚（閉リンク機構）の扱い**
   - URDF は木構造のみを表現でき、5節リンク等の閉ループ機構はそのまま表現できません。
   - 自律移動（SLAM / Nav2 / Gazebo DiffDrive）用途では、**基準脚長（例: 走行時の固定脚高さ）で固定した車体＋左右脚サブアセンブリを `base_link`（剛体）** とし、**左右ホイールのみを `continuous` ジョイント** としてエクスポートするのが最も安定します。
   - 左右ホイールジョイントの名前は `left_wheel_joint` / `right_wheel_joint`、回転軸はどちらも `0 1 0`（+Y 軸）に揃えてください。
3. **Mid-360 の扱い**
   - Mid-360 本体を CAD アセンブリに含めても構いませんが、TF（`mid360_link`, `mid360_imu_link`）と Gazebo センサ定義は `urdf/sensors/mid360.urdf.xacro` 側で管理します。
   - CAD 上の Mid-360 取付位置（`base_link` 原点からの `x, y, z, roll, pitch, yaw`）だけ控え、xacro 引数へ反映してください。
4. **軽量化と単位系**
   - 質量特性・慣性テンソルは exporter が自動計算しますが、単位が `kg` / `m` / `kg*m^2` になっているか確認してください（極端に小さい質量・負の対角慣性は Gazebo が不安定になります）。
   - `<collision>` 用の STL はメッシュを粗くするか、xacro 側で単純形状（Box / Cylinder）に置き換えることを推奨します。

## 2. `sw_urdf_exporter` での出力と配置

Windows の SolidWorks で `sw_urdf_exporter` から出力したパッケージ一式のうち、以下を本リポジトリへコピーします。

1. メッシュファイル（`.stl` / `.dae`）→ `src/balancing_description/meshes/cad/`
2. 出力された `.urdf` → `src/balancing_description/urdf/cad/balancing_cad.urdf.xacro` として配置

### 配置後の調整ポイント
- メッシュパスを `package://balancing_description/meshes/cad/<file>.stl` に書き換えます。
- 出力 `.urdf` の `<robot name="...">` を残したまま xacro マクロ化するか、`base_footprint` → `base_link` の固定ジョイントと重複しないように調整します。
- 不要になった仮モデル（`balancing_base.urdf.xacro`）の代わりに、`balancing.urdf.xacro` の `use_cad_mesh:=true` で読み込めるように `urdf/cad/balancing_cad.urdf.xacro` を整えます。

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
