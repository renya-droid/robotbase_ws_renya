# 1018 地図と 1018_2 waypoint の5基設定案

`bank.yaml` には、1019ele地図スクリーンショットにある左3基・右2基の座標案を入力した。A/B/C は左の上/中/下、E/F は右の上/下を指す仮ラベルで、`id: 1..5` はこの順に対応する。実際の号機番号ではない。既存の左中央 B のドアと多角形は `config/entry.local.yaml` の値をそのまま使用した。残りは同じ大きさという指定に従って、1019ele PGM の区画位置に平行移動または180度回転した。PGMの画像座標を、使用する1018地図の origin/resolution で地図座標に換算した。生成方法は `tools/derive_1018_bank.py` にある。

各号機に出発側ドア、かご範囲、接近点、13F側の形状を割り当て、到着後の経路は共通の `1126.yaml` にした。13F側は1018の複製地図を前提とする。地図画像では A のかご上部などが未観測領域で、PGMだけでは扉端点・かご内壁・13Fの配置を実測値として確定できない。

`site.yaml` の `measurements_reviewed: false` は維持する。ユーザー指定の実験のため `allow_unreviewed_trial: true` を設定し、このプロファイルだけ制御ノードを起動可能にした。これは実測確認済みを意味しない。起動直後は waypoint 待機で、通常の走行開始操作と安全監視を維持する。各ドアと接近点、13Fの各かご位置と地図、車体の通過幅、map/scan/AMCL/IMU/TF/Domain、Nav2 footprint、停止 mux、目的階確認を現場で照合し、必要なら座標を修正する。現行 `current` プロファイルは変更していない。

5基のドア検出だけを実機で観測するには操作GUIで `1018_bank_template` を選び、「複数基のドア観測ノードを起動（走行なし）」を押す。端末では `ELEVATOR_PROFILE=1018_bank_template bash bash/observe_bank.sh` を使える。これは設定した基数の `elevator_door_node` だけを起動し、制御ノードや走行指令を起動しない。`/scan3` と `/amcl_pose` が有効でなければドア状態は `UNKNOWN` のままになる。終了はGUIの「ドア観測ノードを終了」または Ctrl+C。`measurements_reviewed` は変更しない。

制御ノードを起動するには操作GUIで `1018_bank_template` を選んで「設定をチェック」後、「制御ノードを起動（複数基試験・waypoint待機）」を押す。端末では `ELEVATOR_PROFILE=1018_bank_template bash bash/start.sh`。通常の `check` と起動前検査、実機Domainでの重複検査を通る必要がある。試験を中止するには `allow_unreviewed_trial: false` に戻す。

GUIから「ココちゃんランチャー2」を開くと同じ `ELEVATOR_PROFILE` を引き継ぐ。出発経路には `1018_2.yaml`、地図には `1018.yaml` を選ぶ。到着側は複製した `1018_13F.yaml` を使い、選択号機の形状で初期位置を設定する。退室後は共通の `1126.yaml` の3点を順に走る。13F目的地座標の手入力や `1126.yaml` の再選択は不要。制御ノードだけの実機起動では5基のDoorNodeとEntryNodeが `WAIT_START` まで正常に進むことを確認した。実際の入室・昇降・13F走行は未実施で、ドア座標と目的地までの経路は現地確認が必要。

独立した「ココちゃんランチャー2」から `1018_2.yaml` を選んだ場合も、環境名が未指定なら自動で `1018_bank_template` を使う。環境名を明示的に `current` にしたランチャーでは混在を防ぐため停止し、GUIとランチャーで同じ環境を選ぶよう表示する。修正後のスクリプトは既存のタブから再実行しても読み込まれる。
