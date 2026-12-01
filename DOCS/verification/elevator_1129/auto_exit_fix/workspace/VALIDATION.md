# 移行セットの確認結果（2026-11-12）

- 元の /home/yakiniku/kuwa_ws/src の2パッケージを別フォルダーにコピー。
- colcon build --base-paths src --symlink-install --packages-select elevator_space_navigation elevator_imu_monitor: 2 packages finished。
- bash/env.shでロボット環境と専用overlayを読み込み、65 tests passed（移行設定・承認プロトコル・既存lift cycle）。
- 未記入設定は終了コード2で拒否。シェル構文・追加Python構文を確認。
- 専用mux設定を生成し、専用停止経路と元のpriority255非常停止の保持を確認。検査用生成物は除去。
- 実行時のROSパッケージ解決先がこのセット自身であることを確認。
- 収録した制御Pythonコードは元kuwa_ws/srcとハッシュ一致（同梱モデル・未使用ノード・設定・文書を除外、梱包定義と説明のみ実機用に変更）、ロボットWS2個・元kuwa checkoutのGit head/ tracked diff一致を確認。
- 研究WSのheadとtracked diffは一致。別作業による顔表示関連の未追跡ファイル増加あり。本作業はそのファイルに触れていない。
- Gitの追加・コミット・pushなし。実機Domainでノード・走行・開始指令は起動していない。

実機は未接続・未走行。1基の実測値、実際のIMU、到着階の自己位置・ドア面でのLiDAR UNKNOWN問題は未検証。
ビルドと単体試験の成功を、実エレベーターでの一連完走の成功とは扱わない。
