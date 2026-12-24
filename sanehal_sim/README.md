# 実機なしでSANEHALの3D LiDAR SLAMを試す

ROS 2 Jazzy / Gazebo Harmonicで仮想SANEHALを動かし、FAST-LIO2のROS 2移植版で
3D点群と軌跡を生成します。Dynamixel・JT16・Raspberry Piは不要です。

## Dockerで起動する

リポジトリのルートで実行します。初回はGazebo、Livox SDK2、FAST-LIOを
ビルドするため時間とディスク容量が必要です。

```bash
# GUIあり（LinuxのX11 / XWayland、ホスト側にxauthが必要）
scripts/sim/run.sh --gui

# GUIなし（リモート環境や最初の動作確認）
scripts/sim/run.sh --headless
```

GUIではGazeboとRVizが開きます。RVizのFixed Frameは`camera_init`です。
表示する蓄積点群地図は`/Laser_map`、推定軌跡は`/path`、ロボット位置は
`/Odometry`です。地図はシミュレーション時刻で1秒ごとに更新されます。
これはループ閉じ込み済みの地図ではありません。
ウィンドウを閉じるだけでは全ノードが停止しないため、起動した端末でCtrl-Cを押します。

```bash
# 停止・コンテナ削除（イメージは残す）
docker compose -f compose.sim.yaml down
```

既定ではソフトウェア描画を使用します。実時間より遅くても、各ノードは
`/clock`によるシミュレーション時刻で動きます。描画用GPUのパススルーは
この構成には含めていません。GUI経路はX11認証cookieを一時ファイルに複製して
読み取り専用で渡します。X11サーバーのアクセス制御を無効にする必要はありません。

## キーボードで走行しながら地図を見る

端末1で`./scripts/sim/run.sh --gui`を起動し、別の端末2で次を実行します。

```bash
scripts/sim/teleop.sh
# 低速で試す場合
scripts/sim/teleop.sh --speed 0.10 --turn 0.30
```

キー操作は**端末2にフォーカスして**行います。GazeboやRVizの画面にフォーカスがあると
操作できません。`READY`が表示されるまで、シミュレーターとFast-LIOの初期化を待ちます。

| キー | 動作 |
| --- | --- |
| W / S、↑ / ↓ | 前進 / 後退 |
| A / D、← / → | その場で左旋回 / 右旋回 |
| Q / E | 前進しながら左旋回 / 右旋回 |
| Z / C | 後退しながら右旋回 / 左旋回 |
| Space / X | 停止 |
| Ctrl-C | 停止してキーボード操作を終了 |

移動キーは押し続けます。OSのキーリピートが必要です。最後のキー入力から
0.6壁時計秒で停止するので、キーを離すか別ウィンドウへフォーカスを移すと停止します。
初回キーリピートまでの待ち時間が長い環境では、押し始めに一瞬停止することがあります。
既定の直進速度は0.15m/s、旋回速度は0.4rad/sです。

RVizの`Accumulated 3D map`に部屋の壁・箱・柱が蓄積され、`LIO path`に軌跡、
`Estimated robot pose`に現在位置が表示されます。`Live registered scan`を有効にすると
最新の点群も重ねられます。地図表示は最新の蓄積点群を保持するため、以前のように
120秒後に古い部分が消える表示ではありません。

最初は中央付近で前進・旋回し、壁が二重にならないか、旋回後にも箱の形が保たれるかを
確認してください。開始位置へ戻って軌跡・地図のずれも見ます。地図が徐々に大きく飛ぶ、
壁が厚くなる、同じ箱が複数現れる場合は推定が崩れています。CPU描画では動きが遅くても、
速度・軌跡はシミュレーション時刻で評価します。

`/Laser_map` は既定で、毎秒最新の `/cloud_registered` を5 cmボクセルにまとめます。
各セルの最初の点を保持し、6万セルを超えると長く観測していないセルから削除します。
XYZのみを配信し、推定器の内部地図には戻しません。起動引数 `voxel_size` と
`max_voxels` で調整できます。`legacy_map:=true` で従来の上限のない配信に戻ります。
PCD保存は[評価用の手順](../docs/phase2.md)で行います。

## センサー・走行の確認

起動後、別の端末で実行します。`compose exec`ではイメージのentrypointが
実行されないため、明示的に環境をsourceします。

```bash
# 5秒分のシミュレーション時刻を観測し、周期・フレーム・点時刻・IMUを確認
# CPU描画では壁時計で時間がかかることがあります。
docker compose -f compose.sim.yaml exec sim bash -lc \
  'source /opt/ros/jazzy/setup.bash; source /opt/slam_ws/install/setup.bash; ros2 run sanehal_sim check_sim.py --require-lio'

# 1秒静止 → 0.1m/sで3秒直進 → 1秒停止し、正解軌跡とLIO移動量を確認
# 障害物へ近づいていない初期位置から実行してください。
docker compose -f compose.sim.yaml exec sim bash -lc \
  'source /opt/ros/jazzy/setup.bash; source /opt/slam_ws/install/setup.bash; ros2 run sanehal_sim check_sim.py --drive --require-lio'
```

`errors: []`ならこの短い試験は成功です。時刻リセット後はFast-LIOも再起動します。
全必須トピックがそろってから共通の観測時間で受信レートを計算します。
必須トピックの時刻が進まない場合、配信間隔や最新データの遅れが0.5シミュレーション秒を
超えた場合、または時計が逆行した場合は試験を中断します。
`--require-lio` 指定時は `/Odometry` も必須です。走行試験の中断時は停止指令を送ります。
走行指令は既存と同じ`/sanehal_base_controller/cmd_vel`の`TwistStamped`です。
起動直後は数秒間静止させ、IMU初期化を待ってください。

手動の旋回試験例（起動中のシミュレーションにだけ送ります）：

```bash
docker compose -f compose.sim.yaml exec sim bash -lc \
  'source /opt/ros/jazzy/setup.bash; source /opt/slam_ws/install/setup.bash; ros2 topic pub -r 20 /sanehal_base_controller/cmd_vel geometry_msgs/msg/TwistStamped "{header: auto, twist: {angular: {z: 0.2}}}" --use-sim-time'
```

指令をCtrl-Cで止めると、コントローラーは0.5シミュレーション秒のタイムアウトで停止します。

## 構成とデータの契約

| データ | ROSトピック | 内容 |
| --- | --- | --- |
| Gazebo生点群 | `/sim/lidar_points` | 16層×600点、360度、上下±15度、0.3–30m、既定10Hz、5Hzに変更可 |
| LIO入力点群 | `/lidar_points` | `hesai_lidar`、Ouster互換フィールド、全点`t=0` |
| IMU | `/lidar_imu` | `imu_link`、200Hz、加速度m/s²、角速度rad/s、Reliable |
| 車輪オドメトリ | `/sanehal_base_controller/odom` | 50Hz、車輪フィードバックから計算 |
| 正解姿勢 | `/sim/ground_truth` | 50Hz、Gazeboモデル姿勢、評価専用 |
| 推定姿勢 | `/Odometry` | FAST-LIO出力、`camera_init → body` |
| 蓄積点群地図 | `/Laser_map` | 1Hz、RVizの地図表示 |
| 推定点群・軌跡 | `/cloud_registered`, `/path` | RViz表示用 |

これはJT16の通信・光学特性を再現するモデルではありません。16層の一般的な
回転式LiDARに似た視野を、瞬間取得する`gpu_lidar`で近似しています。
点群は各フレームの同一時刻に描画されるので、点ごとの走査時間を捏造しません。
`cloud_adapter.py`は有限点だけを取り出し、仰角からringを求め、全点の`t`を0 nsにします。

採用FAST-LIOのVelodyne入力経路は時刻が0だと走査時刻を推定するため、
設定ではOuster入力経路（`lidar_type: 3`）を使います。これにより実在しない
走査中の動きを補正することを避けます。高速走行時の走査歪み補正は評価対象外です。

仮想IMUはLiDARと同位置・同方向です。`extrinsic_T`はゼロ、`extrinsic_R`は単位行列です。
初期構成は無雑音で、まず配線・時刻・TF・推定処理を確認します。後からIMU雑音、
LiDAR距離雑音、欠落、5Hz点群、傾斜路などを一つずつ追加して比較できます。

TFの配信元は次の通りです。

- `diff_drive_controller`: `odom → base_footprint`
- `robot_state_publisher`: 車体・センサー間のTF
- FAST-LIO: `camera_init → body`

両方のツリーは意図的に独立させています。`body`は推定IMU姿勢であり、
`base_footprint`へそのまま置き換えません。正解姿勢はTFに接続せず、推定入力にも使いません。
推定軌跡と正解軌跡の定量比較には初期姿勢とIMUの取り付けオフセットを揃えます。
`check_sim.py`の比較は短い直進の平面移動量差で、ATEや周回精度の評価ではありません。

## ホストにJazzy / Harmonicがある場合

Gazeboだけの確認はFAST-LIO依存をビルドせずに行えます。
[開発PCでの配置](../README.md)に従って本体とシミュレーターを並べます。ホストで直接実行する場合はDockerのネットワーク隔離が適用されません。
同じPCで実機と同じROSドメインを使用しないでください。以下の環境変数は関連する全端末に設定します。

```bash
sudo apt-get update
sudo apt-get install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-xacro python3-yaml python3-colcon-common-extensions
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=101
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd ~/ws_sanehal
# 本体がない場合だけ、初回に車体モデルを取得
if [ ! -f src/sanehal/sanehal_vehicle_description/package.xml ] && [ ! -d src/sanehal_vehicle_description ]; then
  src/sanehal_sim/scripts/sim/fetch_vehicle.sh src
fi
colcon build --symlink-install --packages-up-to sanehal_sim sanehal_slam3d
source install/setup.bash
ros2 launch sanehal_sim sim.launch.py
```

FAST-LIOの依存は[`slam3d_depends.repos`](../slam3d_depends.repos)で固定しています。
SDK2・Livox driverの準備も必要なため、最初はDockerで一括構築する方法を推奨します。
具体的なビルド手順は[`docker/sim/Dockerfile`](../docker/sim/Dockerfile)にあります。
本体がある場合はその車体モデルを共有し、単独構成では[固定コミット](../vehicle.repos)を使います。

## 走行確認の結果

直進・旋回を含む45秒の試験では、初期姿勢を合わせた軌跡誤差RMSEは約7.7mm、
地図点からワールドの壁・箱などの表面までの距離は95%が約9.8mm以内でした。
理想センサーでの初期確認で、実機精度やループ閉じ込みの評価ではありません。
詳細と点群地図の図は[検証記録](../docs/slam3d_sim_validation.md)を参照してください。

## 条件別の評価

[フェーズ2の計測結果と再現手順](../docs/phase2.md)に、5 Hz、雑音、欠落、傾斜路、
静止試験と地図の負荷比較をまとめました。手動で起動するときは
`sim_fastlio.launch.py` に `lidar_hz:=5`、`imu_noise:=true`、
`range_sigma:=0.01`（m）、`drop_every:=5`（5フレームに1回欠落）を個別に渡せます。
`check_sim.py` には点群の受信期待値を渡します。5 Hzでは `--cloud-hz 5`、
10 Hzから5回に1回欠落させた場合は `--cloud-hz 8` です。

参考: [Gazebo ROS連携](https://gazebosim.org/docs/harmonic/ros2_integration/)、
[gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)、
[採用FAST-LIO ROS 2移植版](https://github.com/Ericsii/FAST_LIO_ROS2)。
