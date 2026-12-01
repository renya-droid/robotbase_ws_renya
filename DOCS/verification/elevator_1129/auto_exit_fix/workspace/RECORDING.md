# エレベーターGUIのROS bag記録

2026-11-21 の記録を Foxglove で再現する手順と表示レイアウトは [FOXGLOVE.md](FOXGLOVE.md) を参照してください。

GUIの「ROS bag記録を開始」で、ココちゃんランチャー2と共通の内容に、エレベーターの観測・候補評価・見送り状態を加えて記録します。「記録を停止して保存」で停止要求を送り、writer終了と保存確認が完了するまで待ちます。

共通部分は選択プロファイルの `site.yaml` にある `robot_workspace` の `bash/startup_bash/record_rosbag.sh` から、実行せずに読み取ります。ランチャー側のトピックリストを二重管理せず、その時点の内容を継承します。トピック数は `python3 tools/configure.py topics` で確認してください。

センサー、odom、TF、速度指令、Nav2経路・コストマップ、アクションstatus/feedback、parameter_events等を共通で記録します。ランチャーと同じMCAP設定を使い、Zstdによるチャンク圧縮と索引を有効にします。`--all-services` と `--include-hidden-topics` も継承します。実機用なので `--use-sim-time` は指定しません。

エレベーター側では以下も収録します。

| 内容 | 主なトピック |
|---|---|
| ドア・かごの形状 | `/elevator_geometry_markers` |
| 安全・危険・未観測等の候補色と目標 | `/elevator_score_markers` |
| 判断に使用した障害物点と、表示専用の光線観測区分 | `/elevator_evidence_markers` |
| 候補格子と各評価時点の領域割合 | `/elevator_candidate_diagnostics` |
| 現在の割合・見送り理由・回数・設定しきい値 | `/elevator_entry_state` |
| 状態遷移・停止理由 | `/elevator_status`、`/elevator_safety_events` |
| ドア、IMU、入退室の目標と操作 | プロファイルで指定したトピック、`/elevator_imu_monitor/state`、`/elevator_navigation_goal`等 |
| 有効化した追加観測・走行監視・研究記録 | `/elevator_observation_diagnostics`、`/elevator_motion_context`、`/elevator_sweep_evaluation`、`/elevator_entry_decision`、`/elevator_motion_distance` |

`/elevator_candidate_diagnostics` は候補判定ごとに発行され、その `area_stats` に以下を保存します。

- `evaluated_at`：評価時刻（ROS時刻）。
- `free_rate`、`danger_rate`、`unknown_rate`：空き・危険・未観測領域の割合（%）。
- `wall_rate`、`door_front_rate`：壁・ドア前として除外した割合（%）。
- 各領域の面積（m²）、`free_count`、`total_count`。

同じメッセージの `cells` にマーカーの元になる候補座標・分類・理由・評価値を保存し、`entry_area_limits` にしきい値、`entry_area_gate_reasons` に割合判定の拒否理由を保存します。周期配信のstateだけに依存せず、見送り後やリセット前の個々の評価を後から確認できます。

新規記録の `evidence` には、判断に使ったscanのheader時刻・frame、判断時刻、障害物点、影、光線区分の品質と件数を保存します。`cells[].ray_evidence` は同じscanから後追いで求める表示用の区分で、現行の停車判断には使用しません。影と光線が競合する点は「空き」に表示しません。`selected_goal` は割合ゲート通過後の候補で、Nav2経路成立前です。過去のbagにはこれらの新規フィールドはありません。

リセット時と、見送り後に次の乗車を再評価する時は、候補・観測マーカーへDELETEALLを配信し、候補診断を `valid: false`、`area_stats: null`、`cells: []` に置き換えます。配信元に残った前回の結果を、新しい記録の有効な評価として扱わないための無効通知です。新しい評価では `valid: true` と `session_id`、`motion_epoch` を保存します。すでにbagに収録された過去の評価は履歴として残ります。

ここでの「占有率」は探索格子の分類割合です。実際の人数や床の占有率ではありません。危険領域には車体干渉や退出経路不成立なども含まれます。しきい値は現在3つとも90%で、最終値は実験後に決めます。定義と見送り動作は [BOARDING_POLICY.md](BOARDING_POLICY.md) を参照してください。

`config/record_qos.yaml` で、地図・TF static・エレベーターのマーカー・候補診断等にtransient-local購読を指定します。録画開始前に一度だけ配信された直近の候補と割合も、配信元が生きていれば受信できます。録画開始前の全履歴を復元する機能ではありません。記録対象でも配信されていないトピックはbagに入りません。

保存先は従来どおり `kuwa_ws2/records/<日本時間の日時>_<識別子>/` です。

| ファイル | 内容 |
|---|---|
| `bag/` | MCAPとROS bagのmetadata.yaml |
| `manifest.json` | プロファイル、コードのハッシュ、ランチャーの収録設定とハッシュ、実際の記録コマンド |
| `recording_topics.txt` | 収録対象トピックの一覧 |
| `rosbag_mcap.yaml`、`record_qos.yaml` | その記録で使った設定のコピー |
| `recording.log` | recorderと保存確認のログ |
| `record_result.json` | recorder・保存確認の終了コード、ファイル保存と収録内容それぞれの確認結果、必須3トピックの受信件数・有効データ件数 |

停止時はSIGINTをwriterへ送り、終了まで待ちます。連続して停止を押しても保存処理を中断しません。その後、ランチャーと同じ `tools/finalize_rosbag.py` でMCAPのFooter/Summaryとmetadataを確認します。続けてbagを読み、`/elevator_geometry_markers`、`/elevator_score_markers`、`/elevator_candidate_diagnostics` の受信件数と有効データ件数を確認します。マーカーはADDを含むメッセージ、割合は候補数が正で割合が有限の0～100%の評価が対象です。DELETEALLや無効通知だけでは有効データとして数えません。

GUIは結果を「保存完了（必要データ確認済み）」「保存済み・マーカー／割合の収録不足」「保存済み・収録内容の確認失敗」「記録・保存失敗」に分けます。ファイル保存に成功しても必須データが0件なら収録不足として終了します。bag自体は消さず、`record_result.json` に不足したトピックと件数を残します。全トピックの配信や全メッセージの内容を保証する確認ではありません。保存確認が終わるまでGUIを開いておいてください。

収録対象は実機を起動せず `python3 tools/configure.py topics` で確認できます。オフラインテストは `bash bash/check_offline.sh`。保存のテストはDDSや実機ノードを起動せず、一時ディレクトリへマーカーと割合をMCAPで書き、停止後に読み戻します。
