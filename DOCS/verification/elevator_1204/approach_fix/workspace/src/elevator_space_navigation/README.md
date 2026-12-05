実機用の入退室制御パッケージです。操作・設定は移行セット最上位のREADME.mdを参照してください。

## 乗車前に降車者へ通路を譲る後退

大学用 `current`・2基用 `current_2cars` と `nakanoshima` の `entry.local.yaml` で以下を有効にしています。
他の既存プロファイルは省略時の無効設定を維持します。

```yaml
exiting_yield_enabled: true
exiting_yield_return_to_wait: true
exiting_yield_distance_m: 0.4
exiting_yield_speed_mps: 0.08
```

受理済みの乗車要求で、車体全体がドア外・オドメトリで静止確認済みの
`WAIT_INITIAL_OPEN` の間だけ検知します。最近の開扉観測を起点に、
LiDARの同じ点群クラスタがかご内からドアへ0.2m以上近づくことを、
0.5秒以上・4回以上の新しいscanで確認します。人物識別ではありません。
ドア方向の移動以上に横へずれる接近は除外し、45度までの斜めの接近も対象にします。
ドア面から0.15m以内の点、静的地図の壁、横移動だけの点群、遠ざかる点群、
同じscanの繰返し、自己位置の飛び・本体の移動では接近判定を進めません。

検知したら古い候補・経路の応答を無効にします。後方と左右の余裕を含む走行領域が
新しいLiDARで観測され、静的地図にも障害物がなく、停止経路・他の走行目標・
後退サーバー・本体の向きを確認できた場合に、Nav2の `/backup` へ低速後退を要求します。
基準座標とBackUpプラグインはbehavior_serverの設定とTFで照合します。
後方の無効値・無限遠・視野外は空きと扱いません。足元センサーの障害物も拒否条件です。
条件が足りなければ、その場で降車者の通過を待ちます。

後退前の待機位置・向きと地図・ドア座標系を保存します。後退は開始要求ごとに最大1回です。
完了後は `YIELD_WAIT_CLEAR` で本体停止、ドア付近の点群の解消が2秒続くこと、
新しい開扉を確認します。`exiting_yield_return_to_wait: true` のときは、
続いて `YIELD_RETURNING` で保存した待機位置へ低速で戻ります。
復帰はNav2の `/drive_on_heading` を使い、固定の0.4mではなく現在位置からの残り距離を指定します。
前方・足元・左右の余裕を含む経路を新しいscanと静的地図で再確認し、
未観測・障害物・未確認の走行機能があれば動かず待ちます。
保存位置へ直進で戻れないほど姿勢・横位置がずれた場合や、座標系が変わった場合は停止します。

復帰の成功応答だけでは入室せず、`YIELD_WAIT_RETURN_STOP` で新しい本体停止を確認します。
保存位置から既定0.08m以内、向きの差が0.08rad以内で、開扉と降車者の不在も再確認してから、
入室前の確認・候補探索・経路生成を最初から行います。
後退できず最初の位置に留まった場合は、余分な復帰動作を送りません。
`exiting_yield_return_to_wait: false` は従来通り後退位置から入室を再検討します。
入室後・退出時には後退しません。
手動停止、前後の障害物、復帰中の人の再接近・開扉確認消失、入力途絶、後退・復帰失敗、向き・位置の異常では既存の停止保持・
Nav2取消を使い、自動再開しません。
記録設定にも `/backup/_action/status` と `/backup/_action/feedback` を追加します。
復帰を有効にすると `/drive_on_heading/_action/status` と `/drive_on_heading/_action/feedback` も記録します。

補助設定の既定値は `exiting_yield.py` にあります。scanは受信・取得とも0.3秒以内、
自己位置は既存の受信・取得期限（大学・中之島では2秒）内であることが必要です。
受信・取得とも0.2秒以内の新しい本体odomで、自己位置をscan取得時刻へ補正します。
必要な時刻のodomがない場合、座標系が一致しない場合、位置の飛び・過大な速度がある場合は
接近判定と後退・復帰を許可しません。静止中に自己位置の更新間隔が長くても、
鮮度確認を保ったまま新しいscanの追跡を続けます。
このBackUpはNav2の計画経路を生成しないため、`sweep_monitor_enabled: true` との
併用は設定チェックで拒否します。後方観測による専用の監視とNav2の衝突チェックを使います。

実機では最初に、後方・足元のLiDAR視野、BackUpの基準座標・速度指令の経路、
人を近づけない条件での後方障害物・入力途絶・手動停止を確認してください。
点群の接近しきい値は現地の観測で調整が必要です。
BackUpの動作仕様は [Nav2 Jazzyの実装](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_behaviors/plugins/back_up.cpp)
と[衝突チェック](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_behaviors/include/nav2_behaviors/plugins/drive_on_heading.hpp)を参照してください。

保存bagの観測だけを確認する場合は、workspace直下で以下を実行します。
この検証はNode・DDS通信・ActionClientを起動せず、後退要求も送りません。

```bash
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 tools/offline_exiting_yield_replay.py \
  records/foxglove_20261129_last_elevator/last_elevator_0.mcap
```

bagだけで降車者の検知率や実後退の動作を検証したとは扱いません。

12月2日の `1202_1` は、記録時の `records/runs/run_cl3eyn5k/entry.effective.yaml` を
`--profile` に指定して確認しました。修正後は乗車前の静止中1061scanのうち1060scanで
時刻を合わせた観測が揃い、20:28:28.023（日本時間）の斜めの接近を検知しました。
15scan・約1.41秒でドア方向へ約0.206m近づいた点群です。以前の自己位置0.5秒制限と
厳しい横移動条件を再現した診断では、接近イベントはありませんでした。

ただし接近時の走行領域596点のうち、車体右側の余裕領域12点は空きを確認できません。
上側LiDARがInfで、足元LiDARの視野外にあたります。後方の未確認点・領域内の実測障害物・
静的地図の障害物はこの時点では検出されていませんが、右側の未確認領域を空きと扱わないため、
修正後もこの場面で後退は許可されません。まず実機を静止させた状態で右側の視野・取付位置・
scan生成条件を確認してください。これらの解析は走行指令を送らずに実施しています。

## 入室後の閉扉確認を省略する設定

`lift_start_after_body_stop: true` は大学用の `current`（`config/entry.local.yaml`）・`current_2cars` と
nakanoshima の `entry.local.yaml` で有効です。他の既存プロファイルは変更していません。
省略時は従来通り閉扉を待ちます。新設定には `lift_exit_door_after_imu_stop: true` が必要です。

新モードの順序は、入室完了 → 車体全体がかご内・オドメトリ静止保持
（既定0.5秒）→ その時点より新しいIMUのSTOPPED → 加速 → 減速 → 停止保持
（既定1秒）→ 停止確定後の新しいOPEN → 退出準備です。
IMUの基準時刻は車体停止確認時刻に置き換わり、入室中・前回のサンプルは使いません。
閉扉やCLOSED→OPENの変化は必要ありません。入室前の開扉確認は維持します。

退出前のOPENは受信時刻とscan・poseの取得時刻がすべてIMU停止確定後である必要があります。
新しいOPENがIMU停止保持中に先行しても退出せず、停止確定後の観測を待ちます。
IMUが移動を示している間の新しいOPENは `DOOR_OPEN_DURING_LIFT_MOTION` で停止します。
退出目標を送る際は従来通り現在の開扉・入力鮮度・経路を再確認するので、
遮蔽・不明・観測途絶では退出しません。退出を開始した後の
`exit_door_check_once`、IMU異常停止、退出後の本体停止・地図切替・waypoint再開は維持します。

大学用とnakanoshimaでは `voice_exit_door_not_visible_enabled: true` も設定しています。
昇降停止後の退出待ち（`WAIT_DESTINATION` / `WAIT_REOPEN`）で扉が遮蔽・不明、
または観測が途絶えた場合は `audio/door_not_visible.wav` を12秒間隔で案内します。
2026-12-02にダウンロードした「ドアが見えません…」の音声を同梱しています。
新しい開扉を確認すると案内を止めます。閉扉が見えている場合は従来の検出中案内を使い、
移動中・退出開始後・停止異常時にはこの案内を流しません。音声は退出条件を変更しません。

IMUでは到着階を識別できません。大学用とnakanoshima に既存の
`lift_auto_exit_after_stop_open: true` は、途中階に停車しないと確認できた実験専用です。
目的階の確認が必要な運用ではこの値を `false` にし、既存の階確認メッセージを使ってください。
人による確認を必須にする場合は `site.yaml` の `require_human_destination: true`
（または `lift_require_human_destination: true`）も設定します。

保存bagの退出準備までの検証は、workspace直下でROSのPython環境を読み込んで実行できます。
このスクリプトはMCAPを直接読み、ROS初期化・DDS通信・速度指令・Nav2目標送信を行いません。

```bash
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 tools/offline_lift_cycle_replay.py \
  records/foxglove_20261129_last_elevator/last_elevator_0.mcap
```

閉扉を隠した新旧モード、目的階確認あり、開扉も隠した条件を比較します。
記録された入室成功後のオドメトリで停止を再確認しますが、
実機の安全性やNav2による退出完了を検証するものではありません。
