# 2026-11-21の完走記録をFoxgloveで見る

対象は [bag_0.mcap](records/20261121_170956_m0j2mqlz/bag/bag_0.mcap)、専用レイアウトは [elevator_success_20261121.layout.json](foxglove/elevator_success_20261121.layout.json)。ROS 2 MCAPなので変換・再生ノードの起動は不要。元のbagは変更していない。

1. Foxglove Desktopで **Open local file(s)**（または `Ctrl+O`）を選び、上記の **`bag_0.mcap`** を開く。`metadata.yaml` は選ばない。
2. **Layouts → Import from file...** で専用レイアウトを読み込む。3D画面は地図、`/scan3`、ドア・かご、停車候補、車体footprint、`/plan`、目標を表示する。右側は制御状態、実験結果、地図切替フラグ、候補診断、`/rosout`。
3. タイムラインを下表の時刻へ移動する。時刻はすべて日本時間。`/elevator_candidate_diagnostics` と状態topicは `std_msgs/String` のJSONなので、右側の **data** を展開する。
4. 終了時はFoxgloveのファイルを閉じる。ROSノードやロボットは起動しない。

| 時刻 | 見る内容 |
|---|---|
| 17:09:57–17:17:00 | 記録全体（182,966メッセージ） |
| **17:14:51.377** | 停車候補の評価。3Dに候補の色、右側に280セルの理由・割合。直前の17:14:46はRESET。 |
| **17:15:39.504** | 車体退出・停止後、旧候補マーカーを消去し地図切替開始。 |
| **17:15:43.284** | `/elevator_map_switch_done=true`、`MAP_SWITCH_DONE`。同じ `map` フレームの内容が1018から1121に切り替わる。 |
| **17:15:44.092** | `/rosout` に `Elevator destination map ready; starting arrival waypoints`。1121側waypoint開始。 |
| **17:16:49.673** | `/rosout` に `All waypoints completed`。7番まで完走。 |

3Dの色は、候補が緑＝有効、赤＝障害物などの危険、紫＝障害物の影、黄＝停車禁止、灰＝静的壁、橙＝退出中心線の不成立、青＝選択目標・footprint。桃色の障害物点・光線観測区分を出す `/elevator_evidence_markers` は**この過去のbagには含まれない**ため、専用レイアウトには入れていない。

候補マーカーは17:15:39以降に消える。評価を見たいときは17:14:51付近へ、1121の地図と到着側の走行を見たいときは17:15:43以降へシークする。右側の `/rosout` は多数のログを含むので、waypointの開始・完了は上記の時刻に合わせて確認する。footprintが見えない場合は3DパネルのTopicsで `/local_costmap/published_footprint` を有効にする。表示が小さい場合は3Dパネルでズームする。

保存結果 [record_result.json](records/20261121_170956_m0j2mqlz/record_result.json) はMCAP保存・内容検査の成功を記録する。全6パネルのtopicがbagに存在することも確認済み。完走の経過と残る課題は [ARRIVAL_1121.md](ARRIVAL_1121.md) の「17:09開始の完走試験」を参照。
