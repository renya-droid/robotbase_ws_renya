# エレベーター実機試験・環境移行手順

2026-11-17。中之島向けの現地情報は未取得。推測した座標は設定していない。
この文書を現行の操作手順とする。README/ARRIVAL_1013ELEの過去の自動退出説明はcurrent環境の設定についての記録。

2026-11-21更新：`current` は**退出・車体停止後**に1121地図へ切り替え、成功時に1121way.yamlへ引き継ぐ。現在の設定は [ARRIVAL_1121.md](ARRIVAL_1121.md)。以下の到着側かご内で行う段階試験は、退出前切替を使う `nakanoshima` と新規コピー用。

## 現状と変更の範囲

作業開始時はmain、f83703a（Initial commit kuwa_ws2）、未コミット変更なし。
既存のIMU判定、ドア観測、Nav2制御、停止保持、waypoint受渡しを利用し、環境切替と段階試験・記録を追加した。
元のconfig/直下の4ファイルは維持。robotbase_ws_renyaとkuwa_wsは変更していない。

| 確認内容 | 現在の区分 |
| --- | --- |
| 11/15の地図切替なし乗車→退出1回完了 | 実機記録あり。再現性・位置の独立実測は未確認 |
| 現地プロファイル選択・不足設定時の起動拒否 | 実装・オフライン検証 |
| 地図内容照合、初期位置、観測更新、消去、退出送信 | 模擬検証。実機での一連動作は未確認 |
| 目的階の人による確認、退出の明示許可 | 実装・模擬検証。階の自動識別なし |
| 停止のゼロTwist・永続lock・Nav2取消 | コード、muxのヘッダー/設定、模擬試験で確認。駆動までの実停止は要実機確認 |
| waypoint開始と完了時の受渡し | 既存コードあり。ロボット側単体試験で確認。現地経路は未設定 |

## 環境の選択

- `current`: config/直下。1018で退出・車体停止後に1121へ切替。地図・自己位置・TF確認後に1121の7地点へ引継ぎ。
- `nakanoshima`: config/profiles/nakanoshima/。Domain・地図・座標は未設定、実測確認false、人の目的階確認必須、map_only。
- `ELEVATOR_PROFILE`は起動・操作・記録の全端末で揃える。未指定はcurrent。未知の環境名をcurrentへ自動フォールバックしない。
- GUIは起動前に環境を選ぶ。制御/記録/状態受信中は変更不可。設定チェック失敗中は制御起動ボタンを無効化する。
- launchを直接呼ぶ場合も `ELEVATOR_PROFILE=<name> ros2 launch <workspace>/tools/real_test.launch.py` とする。実機用には検査付きのbash/start.shを推奨。

現環境を残した段階試験用コピーを作る（この操作自体はROSへ接続しない）:

```bash
cd ~/kuwa_ws2
python3 tools/new_profile.py bench_map --source current --exit-mode map_only
python3 tools/new_profile.py bench_preview --source current --exit-mode preview
python3 tools/new_profile.py bench_manual --source current --exit-mode manual
ELEVATOR_PROFILE=bench_manual python3 tools/configure.py check
```

コピーは人の目的階確認を必須にする。既存プロファイルの上書きは拒否。
現地値はnakanoshimaの各ファイルへ記入し、確認後にsite.yamlのmeasurements_reviewedをtrueにする。
`site.yaml`のdeparture_waypoint_file/departure_wait_waypoint_number/arrival_waypoint_fileは運用メモであり、経路を自動選択する指令ではない。未設定の間は手動の待機位置合わせで試験し、waypoint経路を推測して実行しない。

## 設定と座標系

すべて長さm、角度rad。ROSのglobal frameはmap。
ドアlocal座標は各階のドア中心を原点、x軸をleft→right、y軸をinside_signで指定したかご内側とする。
local姿勢のyawはドアのx軸からmap上で反時計回りに測る。inside_sign=+1なら、かご内向きが+π/2、外向きが-π/2。

| 設定 | 設定場所 | 座標の所属・用途 |
| --- | --- | --- |
| robot_workspace、ROS Domain、mux_config | site.yaml | 同じロボットの実機環境。67/74は既存のシミュレーション用として拒否 |
| map_yaml_path | entry.local.yamlのentry | 出発地図。AMCLと/mapの初期地図をこれに合わせる |
| door_left/right_x/y、inside_sign | entry.local.yamlのdoor/entry両方 | 出発地図map。両ノードの不一致は起動拒否。幅は両端間の距離 |
| elevator_polygon_x/y | entry.local.yamlのentry | 出発地図mapでのかご外周 |
| elevator_local_*、door_front_local_* | 同上 | 出発側ドアlocal。探索範囲・停車禁止帯 |
| door_detection_x_margin、door_closed_band、door_open_depth、door_min_observation_beams、door_open/closed_ratio、door_open/close_confirm_sec | entry.local.yamlのdoor | 出発側の観測帯・必要点数・継続時間。幅方向の観測帯はドア幅からmarginを引いて決まる |
| 同じ観測パラメータ | entry.local.yamlのelevator_door_arrival（任意） | 到着側だけの観測設定。省略時は出発側から継承。座標/入力topicの上書きはここでは受け付けない |
| 待機位置 | robotbaseの出発側waypointファイル | 出発地図map。入退室開始時は車体全体がドア外、停止済みであることを確認。kuwa_ws2が待機位置へ勝手に移動する機能は追加していない |
| entry_fixed_local_pose: [x,y,yaw] | entry.local.yamlのentry | 任意の乗車停止位置。出発ドアlocal。空配列なら既存の空き空間探索。固定時も既存の壁・人・footprint・退出経路確認を適用 |
| arrival_geometry_file | entry.local.yamlのentry | 到着側設定ファイル。相対パスは選択プロファイルから解決 |
| map_yaml_path、ドア両端、かご外周など | arrival.local.yaml | 到着地図mapの実測座標。出発側と混ぜない |
| arrival_initial_pose: [x,y,yaw] | entry.local.yamlのentry | 到着地図mapでのAMCL初期位置。空配列なら到着かご面積重心＋出発ドアに対する向きの引継ぎ。実位置を測定した保証にはならない |
| arrival_exit_local_pose: [x,y,yaw] | 同上 | 到着側ドアlocalでの退出位置・向き。空配列なら既存のmanual_exit_local_x/y＋外向き。全車体がドア外になる位置を設定 |
| manual_exit_local_x/y | 同上 | 切替なし時は現地図のドアlocal。切替あり時は更新された到着側ドアlocal。出発側mapの絶対座標ではない |
| switch_map_before_exit / switch_map_after_exit | 同上 | 退出前/退出後の切替。両方trueは禁止 |
| exit_map_yaml_path / exit_map_geometry_file | 同上 | 退出後の切替先地図と実測ドア座標。退出時の実際の姿勢をドア基準で到着地図へ変換 |
| lift_auto_exit_after_stop_open | 同上 | IMU停止・停止後開扉で自動許可するか。falseなら既存のconfirm-floorが必要 |
| require_human_destination | site.yaml | trueと自動許可trueの組合せは禁止。launchで制御ノードへも渡す |
| arrival_exit_mode | entry.local.yamlのentry | 下記の段階試験モード |
| scan_topic、pose_topic、odom_topic、motion_base_frame | entry.local.yaml | 実際のセンサーとTF名。到着ドアにも共通入力を渡す。退出前切替は/amcl_pose・実AMCLを前提とする |

出発地図と/mapの内容が一致しなければ開始を拒否する。切替時に旧目標、旧yaw、固定乗車位置、待機中の候補を破棄し、旧planner/goal callbackの世代を無効化する。
既存waypoint/操作ツールとの公開インターフェース（/elevator_cycle_start、/elevator_entry_state、/elevator_floor_confirmation、/elevator_imu_monitor/state）は共通名を維持する。片側だけ変更して連携を切らないよう設定検査で拒否する。生IMU・LiDAR・odomの入力topicやbase frameは実機に合わせて設定できる。
地図画像は現在の検証実装では8bit・不透明・trinaryのみ。異なるmodeや透過画像は理由を表示して拒否する。地図原点yawのある地図は静的壁判定の座標変換にも反映する。

## 到着確認と段階試験

**IMU停止＋開扉は目的階の証明ではない。** 現地用・新規コピーのプロファイルでは、人が実際の階を確認するまで切替に進まない。
途中階ではconfirm-floorを送らない。再閉扉すると次のlegとなり、次の昇降・停止と新しい承認が必要。古い到着IDの承認は使えない。

| モード | 到着後の動作 | 退出指令 |
| --- | --- | --- |
| map_only | LOAD→初期位置→観測確認→両costmap消去→ARRIVAL_HOLD | 送らない。退出許可サービスも拒否 |
| preview | 上記＋到着地図の退出目標を状態/GUIと/elevator_exit_previewへ表示 | 送らない。退出許可サービスも拒否 |
| manual | 上記＋同じ目標表示。人のrelease-exitを待つ | 明示許可後に観測を再確認し1回送る |
| auto | 準備完了後、既存の開扉待機を経て退出 | 自動。ただし目的階確認の要否は別設定 |

map_onlyでも初期位置と観測の成立まで進める。「地図だけを強制的に切り替えて他の確認を飛ばす」モードではない。
manualの許可は今回の到着待機に対してのみ有効。連打や重複サービス要求で目標を重ねて送らない。
ARRIVAL_HOLD中もIMU・ドア周期・昇降待機の期限を監視する。無期限の待機ではなく、期限超過や確認喪失時は停止保持となる。

到着地図確認はLoadMap成功コードに加え、応答mapと要求後に受信した/mapの解像度・原点・寸法・占有セルhashを設定ファイルの内容と照合する。
切替前のAMCL/TF、初期位置設定前のLiDAR・ドア判定の元データは退出確認に使わない。
AMCL/TFの鮮度、AMCLの共分散、初期位置との距離・向き、TFとの整合、かご内footprint、到着側OPEN、odomによる車体停止を別々に確認し、未成立理由を記録する。
共分散や初期位置との一致だけで実世界との整合は証明できない。LaserScanと地図壁の重なりは人も確認する。

## 現環境で行う最短の実機試験と合格条件

最初に `bash bash/check_offline.sh`。これは実機ノードを起動しない。
その後は付き添い者が物理停止を使える状態で、低速・退出先を確保し、各試験を別サイクルで行う。

1. **停止経路の確認**: ロボット側の正しいmux設定・ドライバーを起動。停止要求時に/cmd_vel_stopが全成分0、lock=true、Nav2取消の結果、最終/cmd_velとodomの停止を確認。Nav2取消受理だけを車体停止の合格にしない。駆動側は人が確認する。
2. **bench_map**: 出発地図1018と初期位置を合わせ、制御・bagを起動。従来どおり乗車、ボタンは人が操作。目的階到着時にconfirm-floor。合格: map内容一致、初期位置map、WAIT_LOCALIZATIONからREADYまで進みARRIVAL_HOLD、退出Nav2目標0件。30秒以内に確認できなければ停止保持。
3. **bench_preview**: 出発地図・初期位置へ戻して制御を再起動し、同じ試験。合格: 到着地図の目標と向きが退出先に一致し、全車体が外に出る位置。退出Nav2目標0件。RVizのPose displayに/elevator_exit_previewを指定できる。
4. **bench_manual**: 同じく別サイクル。人が到着地図・scan整合・退出先を確認してrelease-exit。合格: nav_requested→nav_accepted→nav_terminal_result(SUCCEEDED)→whole_body_exit_stopped→FINISHED、退出目標1件。途中停止時は再送で押し切らない。
5. **waypoint**: 最後に既知の待機位置をelevator=trueにした経路で試す。同一地図なら完了後の次点へ、地図切替ありなら旧経路を終了し、新しい地図の経路を人が選択する。

各段階で失敗したら、後の段階へ進まずbagとmanifestを保存する。初回から現地でautoを選ぶことは推奨しない。

## 起動・操作・停止

各端末で同じ環境名を指定する。以下はbench_manualの例。制御/記録のコマンドは実機へ接続するため、人が実機試験時に実行する。

```bash
cd ~/kuwa_ws2
export ELEVATOR_PROFILE=bench_manual
python3 tools/configure.py check
bash bash/build.sh                 # ビルドのみ。ノードは起動しない
bash bash/start.sh                 # 制御起動、開始要求待ち
```

別端末（同じexport）:

```bash
bash bash/record.sh
# 以降はさらに別端末で、同じexportを設定して操作
bash bash/operate.sh status
bash bash/operate.sh start          # 人がSTART入力。waypoint連携時はそちらから開始
bash bash/operate.sh confirm-floor  # 実際の目的階を人が確認。設定した階名、空ならEXITを入力
bash bash/operate.sh release-exit   # manualでのみ、人が目標確認後EXIT入力
bash bash/operate.sh stop
bash bash/operate.sh takeover       # 異常停止後、Nav2終端を確認してキー操作へ引継ぎ
```

GUIの③は目的階確認、④はmanualモードの退出許可。currentの自動許可設定を人確認モードと取り違えないこと。

停止要求はソフトウェア停止。実停止とNav2終端を確認してから制御・記録をCtrl+Cで終了する。
停止lockはtimeout=0のため、制御終了や再起動だけでは解除しない。異常停止後にキー操作が必要な場合は、Nav2終端を確認して `takeover` を明示的に実行する。これによりエレベーター制御の新しい走行目標は禁止したまま、専用停止lockとゼロ速度の連続出力を解除する。再び自動入退室するには制御ノードを再起動する。
異常後に、動作再開のためだけに/elevator_safety_stop=falseを直接送らない。

### 失敗後の復帰

- 敷居/かご内で停止した場合: 原因、Nav2取消終端、車体停止を確認。`takeover` でキー操作へ引き継いで人が車体を退避させる。自動的に乗降をやり直す機能はない。
- 入室失敗: 停止保持中は `takeover` でキー操作へ引き継げる。車体をドア外の待機位置へ戻し、停止・地図・初期位置を確認して制御を再起動。新しい開始要求で始める。
- 地図切替要求後の失敗: サービスが遅れて地図を変える可能性もあるため、まず実際の/mapを確認。初期位置・ドア座標とセットで使用地図を決める。元からやり直すなら出発地図/初期位置へ戻し、制御を再起動。ノード内のreset_stopで古い目標へ復帰させる操作は拒否する。
- map_only/previewの合格後も、その場でモードを変更して続行しない。別サイクルで再起動し、新しい到着IDで次段階を試す。
- 状態/サービス応答不明時は指令を繰り返さずstatus・bag・停止状態を確認する。

## 停止・障害物対応・waypoint接続の確認結果

Nav2の通常経路: controller→/cmd_vel_nav→velocity_smoother→/cmd_vel_smoothed→twist_mux→/cmd_vel→Roboteq（実際のドライバ設定cmdvel_topic）。
停止経路: kuwa_ws2が/cmd_vel_stopへゼロTwist、/elevator_safety_stopへtrueを配信し、同時に所有するNav2 goalをcancelする。
muxでは専用入力と永続lockがpriority254、通常Nav2が10、物理停止/stopが255。
インストール済みtwist_muxのtopic_handle.hppではgetPriority()<lock_priorityがmask条件で、254のゼロ入力は自身の254lockで遮断されない。
本番の読み込みパラメータと購読先はStopRouteで継続確認する。ただし駆動までの配線・応答・停止距離の実測は未確認。

ドア再判定による走行中停止は変更していない。既存Nav2のlocal costmapには/scan3と/hokuyo_scan_filteredの障害物layer、MPPIにはfootprint衝突判定がある。
これは現場の閉扉や人への対応を保証するものではない。扉の保持・人の遮蔽・停止距離は実機で確認する。
IMU閾値と判定アルゴリズムも変更していない。

ロボット側の既存ElevatorTaskLinkは/elevator_cycle_startでIDを受け取り、/elevator_entry_stateのsession・sequence・cycle_idを照合して待機する。
NG結果・状態途絶・取消不明時には次waypointへ進まない。同一地図で成功した場合は既存経路を続ける。1018経路から1121へ切り替えた場合は、切替先地図・安全状態を照合し、1121way.yamlの1番から開始する。別の出発経路は到着経路を自動選択しない。

## 次回bagで原因を区別するための記録

- 全安全イベントにROS時刻・Unix時刻・steady時刻、状態、理由、Nav2 tokenを記録。
- Nav2要求のmap座標/yaw、受理/拒否、UUID、終端statusと提供されるerror_code/error_msgを別イベントで記録。
- 地図要求・内容確認、初期位置要求/応答、両costmap消去要求/応答、待機理由、退出目標preview、明示許可を記録。
- 状態にAMCL/LiDAR鮮度、IMU/odomの受信経過、TF確認時刻、AMCL共分散、待機理由を含める。TFの生データもbagへ保存。
- IMUの生/鉛直/フィルター値、判定、pulse/candidate/braking、時間経過、使用閾値を記録。閾値は変更していない。
- 0.5mを超える連続AMCL位置変化はamcl_position_stepとして記録するが、これだけで原因を決めたり停止させたりはしない。
- bagには/rosout、/initialpose、Nav2 action status、制御目標、preview、各段のcmd_vel、/stopも追加。選択環境の入力topicを記録する。
- Nav2が利用する/odom/filteredと/hokuyo_scan_filteredも追加記録する。現地で追加・変更する場合はsite.yamlのextra_record_topics（文字列リスト）で指定する。
- 起動ごとにrecords/runs/run_*/manifest.jsonとentry.effective.yamlを保存。環境名、Git commit/branch/未コミット状態、設定とコード/地図画像hash、実際に渡すentry/到着ドア設定を保存し、安全イベントにも初回出力する。
- 記録開始時にもbag隣にmanifest.jsonを保存。実際の制御起動時のmanifestは状態のrun_manifest_pathで追跡できる。

17:04のABORTED、減速見逃し、約15mの自己位置変化、複数入力途絶の原因は未確定。次回の時刻付き情報で照合する。

## 現地で集める情報・来週までの優先順位

必須: 出発/到着地図YAMLと画像、ROS Domain、TF名・各入力topic、両階のドア両端とinside_sign、かご外周、車体寸法、ドア観測帯、実際の待機位置、退出先の通行可能範囲と目標向き、到着初期位置、実際の階を確認する人、停止経路と停止距離。
waypoint利用時は出発/到着の経路ファイルと待機点番号、elevatorフラグ、どの時点で走行権を移すかも確認する。

来週までに必須なのは、上記設定の採取→停止確認→map_only→preview→manualの実機合格と、そのbagの再確認。
後回しにできるのは、卒論比較機能、複数EV自動選択、目的階の自動識別、別地図のwaypoint経路の自動再開、IMU閾値の根拠のない調整。
