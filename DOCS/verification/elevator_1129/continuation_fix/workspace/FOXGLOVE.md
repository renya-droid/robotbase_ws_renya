# 2026-11-21 のエレベーター記録を Foxglove で見る

**17:09開始の完走記録**は [FOXGLOVE_SUCCESS_20261121.md](FOXGLOVE_SUCCESS_20261121.md) と専用レイアウトを使用してください。以下は13:26開始の別の記録です。

対象は `records/20261121_132620_wxm28ag9/bag/bag_0.mcap` です。ROS 2 の MCAP なので変換せずに Foxglove Desktop で開けます。元の記録は変更しません。`metadata.yaml` ではなく **`bag_0.mcap`** を選択してください。

1. Foxglove Desktop を起動し、`Ctrl+O` または **Open local file(s)** から上記 MCAP を開きます。
2. **Layouts → Import from file...** で [`foxglove/elevator_20261121.layout.json`](foxglove/elevator_20261121.layout.json) を読み込みます。
3. タイムラインを **2026-11-21 13:30:46.7 JST**（記録開始から約 **4分25.5秒**）へ移動します。評価マーカーが消去される **13:31:34.7 JST** より前を表示します。3D の表示座標は `map` です。
4. 左側の 3D パネルに地図、ロボットの走行中のfootprint、ドア・かごの形状、候補の色、レーザーと経路を表示します。右側で候補診断、進入状態、ステータスを確認します。候補診断は `std_msgs/String` に JSON を格納しているため、Raw Messages の `data` フィールドを展開してください。

エレベーター用の記録設定には `/local_costmap/published_footprint`、`/tf`、`/tf_static`、`/amcl_pose`、`/map` が含まれるため、エレベーター用bagだけで走行中の車体外形と自己位置を確認できます。レイアウトの3Dパネルで `/local_costmap/published_footprint` が表示されない場合は、Topics欄で目のアイコンをオンにしてください。1121への切替とwaypoint引継ぎを見る場合は、退室後のwaypoint開始まで記録を続けてください。

footprintは車体を上から見た輪郭です。立体のロボットモデルも見たい場合は、Foxglove Desktopの3Dパネルで **Add custom layer → URDF** を選び、File pathに `/home/koko-chan-nuc/robotbase_ws_renya/src/robotbase_bringup/urdf/robotbase.urdf`、Frame prefixに `robot/` を指定します。MCAP単体にはURDF本文が入っていないため、ローカルファイルを指定する必要があります。

数値の割合を Foxglove の Plot/Raw Messages で個別に使いたい場合は、User Scripts に [`foxglove/candidate_area_stats.ts`](foxglove/candidate_area_stats.ts) を貼り付けてください。出力 `/foxglove/elevator_area_stats` の `free_rate`、`danger_rate`、`unknown_rate` などが数値フィールドになります。この記録で有効な候補評価は **1回** なので、Plot に出る点も1点です。

## この記録で確認した内容

| 時刻 (JST) | 内容 |
|---|---|
| 13:26:21–13:34:47 | 8分26秒、187,750メッセージ、94.7 MiB |
| 13:30:46.7 | 有効な候補評価。280セル、空き15.36%、危険27.86%、未観測11.79% |
| 13:31:34.7 | 候補評価を無効化し、マーカーを消去。到着側地図へ切替 |

`record_result.json` では MCAP の保存・内容確認に成功しています。候補のマーカーは3メッセージ中1メッセージに ADD があり、残りは消去です。末尾へ移動すると候補が見えないのは、この記録どおりの動作です。地図は13:31:34に同じ `map` フレームで切り替わります。前後の地図を比較するときは、それぞれの時刻にシークしてください。

Foxglove 公式: [ローカルファイルを開く](https://docs.foxglove.dev/docs/visualization/connecting/local-data)、[レイアウトを読み込む](https://docs.foxglove.dev/docs/visualization/layouts)、[3Dパネル](https://docs.foxglove.dev/docs/visualization/panels/3d)、[User Scripts](https://docs.foxglove.dev/docs/visualization/user-scripts)。
