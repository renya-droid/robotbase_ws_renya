# 入退室中のMPPIの重み切替（2026-11-18）

既存のinflation radius切替に合わせて、MPPIの前進優先を弱めます。入退室開始前にcontroller_serverから変更前の値を取得し、コストマップと重みの変更成功を全て確認してから走行目標を送ります。現在のNav2設定は後退速度を許可しており、通常の重みはPreferForwardが40、PathAngleが5です。復帰には固定値ではなく、その回の開始前に取得した値を使います。

設定は `config/entry.local.yaml` の `elevator_entry_map_diff.ros__parameters` です。別プロファイルでは、その `entry.local.yaml` を使います。

```yaml
dynamic_costmap_profile: true
dynamic_controller_profile: true
controller_plugin_id: FollowPath
entry_prefer_forward_cost_weight: 0.0
entry_path_angle_cost_weight: 0.0
nav_profile_timeout_sec: 5.0
```

- `FollowPath.PreferForwardCritic.cost_weight`：前進優先の重みを0にします。
- `FollowPath.PathAngleCritic.cost_weight`：現在の前向きに経路へ揃える角度評価の重みを0にします。
- 完了・中断・通常終了時は、Nav2目標の終端を待ってから変更前の値へ戻します。停止要求を出した場合、復帰しても走行を自動再開しません。
- 退出後に地図を切り替える現在の設定では、車体全体の退出・停止確認後に重みの復帰と地図切替を並行して始めます。両方の完了を確認するまで一連動作の完了にしません。
- 次の入退室では通常値を再取得します。MPPI以外、後退速度が許可されていない設定、必要なcriticがない設定では変更せず停止処理に進みます。
- パラメーター応答の異常・タイムアウトでは新規目標を送りません。送信済みの変更が未確定なら、その応答を待ってから復帰を試みます。通常終了時の確認待ちは既存の8秒上限で、未確認のままならログに残します。

重みの設定範囲は0以上の有限値です。`dynamic_controller_profile: false` で重みの切替を無効にできます。重みの切替を有効にするには `dynamic_costmap_profile: true` も必要です。反映には停止状態で制御ノードを再起動します。Nav2自体の設定ファイルは書き換えません。

これは後退を選びやすくする変更です。旋回禁止や必ず後退する制御ではありません。退出目標は従来どおり外向きなので、目標姿勢へ合わせる旋回が残る可能性があります。旋回を避けて後退出室させるには、退出目標姿勢・経路生成・復旧動作も合わせて検討する必要があります。速度制限、障害物評価、GoalAngleCritic、PathAngleCriticのmodeは変更しません。criticの意味は[Nav2 Jazzy MPPI設定資料](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/mppi_controller/configuring_mppic/)を参照してください。

`/elevator_entry_state` の `controller_weights` に有効状態・保存した元の値・取得待ち状態を出します。`/elevator_safety_events` に `controller_weights_captured` と `controller_weights_requested` を出します。どちらのトピックもGUIのROS bag収録対象です。

実機走行は行っていません。`bash bash/check_offline.sh` でメッセージと疑似サービスを使い、取得・切替待ち・中断・異常・遅延応答・終了時復帰を確認します。
