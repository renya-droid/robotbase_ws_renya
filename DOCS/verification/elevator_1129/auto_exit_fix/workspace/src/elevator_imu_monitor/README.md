# IMUによるエレベータ昇降監視

独立ROS 2ノードです。既定では入室・ドア・Nav2・GUIへ制御を送りません。
`/imu`（`sensor_msgs/msg/Imu`）だけを購読し、監視用JSONとログを出します。
速度指令、入室開始、ドア操作は送りません。

## 既にビルド済みの環境で単体試験する

ロボットとエレベータを停止させた状態で、次を実行します。
通常のエレベータGUI、Nav2、ドア操作ノードの起動は不要です。
IMUドライバは起動済みで `/imu` を配信している必要があります。

```bash
cd ~/kuwa_ws
source elevator_entry_nuc_bundle/launcher2_env.sh
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch elevator_imu_monitor monitor.launch.py
```

別端末も同じ3つの環境ファイルを読み込んでから、次で結果を確認します。

```bash
ros2 topic echo /elevator_imu_monitor/state
```

`CALIBRATING`から`STOPPED_ESTIMATED`になって基準計測が完了したことを確認します。
「加速度が不安定です」と出る場合は基準計測をやり直しており、昇降を判定できる状態ではありません。
等速移動中にも加速度が安定することがあるため、基準計測中の実際の停止は操作者が確認してください。
終了は起動した端末のCtrl+Cです。このノードは走行・ドア操作を行いません。

2026-11-09の短時間の単体接続試験は
[記録](../../analysis/imu_standalone_20261109/README.md)に保存しています。
実機での昇降精度を検証した記録とは区別してください。

## 初回ビルドと起動

```bash
cd ~/kuwa_ws
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-select elevator_imu_monitor --symlink-install
source install/setup.bash
source elevator_entry_nuc_bundle/launcher2_env.sh  # ランチャー2と同じ実機Domainを使う
ros2 launch elevator_imu_monitor monitor.launch.py
```

`ROS_DOMAIN_ID` はIMUドライバと同じ値に合わせてください。
別のIMUトピックを使う場合は、起動コマンド末尾に
`imu_topic:=/imu/data` のように指定できます。
設定ファイルを差し替える場合は `params_file:=/absolute/path/to/monitor.yaml` を指定します。

IMUを別途起動し、エレベータとロボットが停止した状態で起動してください。
初期設定では3秒以上・30サンプル以上の安定した値で基準を計測します。
重力と定常バイアスを含む基準値を引き、平滑化した鉛直加速度を判定します。
起動中の継続的な加速度も静止と誤認しうるため、実際の停止確認が必要です。

別端末で監視できます（同じROS環境とDomain IDを設定）。

```bash
ros2 topic echo /elevator_imu_monitor/state
```

停止後の再基準計測:

```bash
ros2 service call /elevator_imu_monitor/recalibrate std_srvs/srv/Trigger '{}'
```

## 出力

| state | 意味 |
|---|---|
| `CALIBRATING` | 停止中の基準値を計測 |
| `STOPPED_ESTIMATED` | 停止推定（等速移動の可能性もある） |
| `UP_ACCELERATING_ESTIMATED` / `DOWN_ACCELERATING_ESTIMATED` | 上昇／下降開始・加速を推定 |
| `UP_CRUISING_ESTIMATED` / `DOWN_CRUISING_ESTIMATED` | 加速後に鉛直加速度が小さくなった状態 |
| `UP_BRAKING_ESTIMATED` / `DOWN_BRAKING_ESTIMATED` | 最初の加速と逆向きの加速度を検出 |
| `IMU_TIMEOUT` | 未受信、または1秒以上データなし |
| `INVALID_IMU` | 必要な測定値や姿勢が無効 |
| `UNKNOWN` | 推定が90秒を超過。停止確認後に再基準計測が必要 |

JSONには日本語の `label`、判定理由 `reason`、基準を引いた平滑化加速度
`vertical_acceleration_mps2`（上向き正）、基準値 `baseline_mps2`、
基準計測済み `calibrated`、推定方向 `estimated_direction`、最終有効サンプルからの秒数
`sample_age_seconds` も入ります。0.5秒ごとに出力し、状態変化は端末にも表示します。

最初の持続する加速度を発進、その逆向きを減速と仮定します。
減速後に加速度が小さい状態が1秒続くと停止を推定します。
IMUだけで等速と静止を直接区別することはできず、途中から観測した場合や振動、
ロボットの運動で推定が外れることがあります。階数・高さ・移動距離は推定しません。
乗降側で明示的に `lift_cycle_enabled: true` を設定した場合だけ、
新しいIMU観測列を昇降確認の条件として利用できます。目的階確認は別の明示入力です。
実機設定・GUIでは有効化していません。連携の状態遷移・模擬結果・制約は
[IMU連携レポート](../../analysis/imu_cycle_integration/REPORT.md) を参照してください。

IMUの途絶、無効データ、frame_id変更では以前の推定を破棄し、再基準計測します。
静止状態で再基準計測できることを確認してください。

連携用JSONには、`schema: 1`、起動ごとの `monitor_id`、推定リセットごとの
`generation`、配信の `sequence`、有効サンプルの `sample_sequence`、
元Imuヘッダの `sample_stamp_ros` を追加しました。同じサンプルの再配信は
sample_sequenceを進めません。元サンプルのヘッダ時刻がゼロ・重複・逆転・
1秒超の過去・0.1秒超の未来ならINVALID_IMUとして推定を破棄します。
しきい値・フィルタ・加速／減速／停止の検出規則は変更していません。

## 設定

設定は `config/monitor.yaml` にあります。しきい値は実機で調整する初期値です。
加速度はm/s²、角速度はrad/sを想定しています。

初期設定は姿勢クォータニオンを使い、IMU座標の加速度をENU世界座標の鉛直上向きに投影します。
現在の実機WT905設定は `/imu` で姿勢・加速度・角速度を配信する構成です。
姿勢が取得できない場合、鉛直に固定されたIMUでのみ固定軸モードを使えます。

```bash
ros2 run elevator_imu_monitor monitor --ros-args \
  --params-file src/elevator_imu_monitor/config/monitor.yaml \
  -p use_orientation:=false -p vertical_axis:=z -p vertical_sign:=1.0
```

`vertical_sign` は指定した軸が上向きなら `1.0`、下向きなら `-1.0` です。
姿勢補正なしでIMUが傾くと重力成分が変わるため、昇降と誤認することがあります。

## テスト

```bash
source /opt/ros/jazzy/setup.bash
PYTHONPATH="src/elevator_imu_monitor:$PYTHONPATH" python3 -m pytest -q src/elevator_imu_monitor/test
```
