"""Audit named stop reasons from current source without importing/starting ROS.

Count reason families, merging exception suffixes and repeated call sites.
Applicability is a manually reviewed configuration classification, not proof of
runtime reachability. General Python/transport exceptions are open-ended.
"""
import ast
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import re
import yaml

ROOT = Path('/home/koko-chan-nuc/kuwa_ws2')
OUT = Path(__file__).resolve().parent
PACKAGE = ROOT/'src/elevator_space_navigation/elevator_space_navigation'

DESCRIPTIONS = '''
STOP_ROUTE_UNVERIFIED *|共通監視|停止経路を未確認|経路確認中・ゴール送信中・走行中にtwist_muxの停止入力・永続ロック・設定照会を確認できなくなった。照会1秒超、最終成功3秒超等。|mux停止、サービス欠測、優先度・timeoutの不一致。
INPUT_INVALID *|共通監視|LiDAR・自己位置が無効|経路確認中またはNav2処理中にscan/poseの受信・ヘッダ鮮度が無効。scanは1秒、poseは2秒、未来時刻許容0.1秒。|scan途絶、AMCL停止、時刻ずれ。
WATCHDOG_DELAY|共通監視|監視周期の遅延|走行等の処理中にwatchdogの実行間隔が0.5秒を超えた。設定周期は0.1秒。|高負荷、重いコールバック、OSの遅延。
DOOR_NOT_CONFIRMED_OPEN|共通監視|必要な開扉確認を喪失|経路確認中や開扉の記憶を持たない走行中に、新鮮な開扉確定がない。現設定では入室・退出の走行ゴール開始後の再判定は原則免除される。|経路計算中の遮蔽、扉判定が古い。扉再判定だけで走行中に必ず止まる設定ではない。
NAV_ACCEPT_TIMEOUT|Nav2・経路|Nav2受付応答の期限超過|NavigateToPose送信後3秒を超えても受付応答なし。|Nav2高負荷、通信・応答処理の遅延。
NAV_RESULT_TIMEOUT|Nav2・経路|走行結果の期限超過|Nav2受付後60秒を超えて終端結果なし。入室・退出の各ゴールで監視。|狭い入口で停滞、障害物、復旧動作の長期化。
NAV_SEND_EXCEPTION *|Nav2・経路|走行ゴール送信の例外|NavigateToPose送信処理で例外。届いていないと断定せず停止・取消する。|Action通信やクライアントの異常。
NAV_REJECTED|Nav2・経路|走行ゴールを拒否|Nav2がNavigateToPoseをaccepted=falseで返した。|Nav2の非稼働・受付拒否。
NAV_RESPONSE_EXCEPTION *|Nav2・経路|走行受付処理の例外|受付応答や結果待ち登録の処理で例外。|Action応答不良・通信異常。
NAV_RESULT_EXCEPTION *|Nav2・経路|走行結果の異常|結果取得で例外、または成功・中止・キャンセル以外の状態を終端結果として受信。|結果応答の不正、通信例外。
NAV_TERMINAL_FAILURE *|Nav2・経路|Nav2が失敗・キャンセル|自分が譲り待ちのため要求した取消を除き、ABORTED/CANCELEDで終端。入室失敗時は安全な退避処理へ進める場合がある。|経路不成立、追従不能、外部からの取消。
PLANNER_SEND_EXCEPTION *|Nav2・経路|経路要求送信の例外|ComputePathToPoseの送信時に例外。|planner Action通信異常。単なる経路なしは乗車見送りと区別。
PLANNER_RESPONSE_EXCEPTION *|Nav2・経路|経路受付処理の例外|ComputePathToPose受付応答の取得に失敗。|planner応答の例外。
PLANNER_RESULT_EXCEPTION *|Nav2・経路|経路結果処理の例外|ComputePathToPoseの結果取得に失敗。|planner結果の例外。
ENTRY_ADMISSION_TIMEOUT|Nav2・経路|入室許可の再確認期限超過|入室ゴール保留後、静止・IMUなどを再確認する10秒の期限を超えた。|経路はあるが車体停止・新鮮な開始条件がそろわない。
CONTROLLER_SNAPSHOT_TIMEOUT|設定切替|通常制御設定の取得待ち超過|MPPIの元設定の照会を発行した後、5秒を超えて未完了。|controller_serverのパラメーター応答停止。
CONTROLLER_SNAPSHOT_FAILED *|設定切替|通常制御設定の取得・検査失敗|元のMPPI重み取得に例外、応答不足、MPPI以外、vx_min>=0、必要critics欠落、無効な重み。|後退できない設定、plugin・criticの不一致。
NAV_PROFILE_UPDATE_TIMEOUT|設定切替|入退室・通常設定の更新待ち超過|パラメーター更新要求が進行中のまま5秒を超え、次の確認呼出しがあった。|global/local costmapまたはcontroller設定更新の応答不良。
NAV_PROFILE_UPDATE_FAILED|設定切替|入退室・通常設定の更新失敗|global/local costmapやMPPI設定更新で拒否・例外・想定と違う応答。|パラメーター名・型・更新拒否。通常設定への復帰時も対象。
PREBOARD_DATA_LOST_DURING_NAVIGATION|乗車前・見送り|データ待ちへ移れない走行状態|乗車前の入力不足を一時待機へ移す際、未終端の走行ゴールがある。|走行中なのに自動復帰可能な待機へ移行しようとした。
PREBOARD_WAIT_BODY_NOT_OUTSIDE|乗車前・見送り|待機位置がドア外ではない|乗車前の入力待ちへ移行・維持する際、有効な姿勢で車体領域がOUTSIDEでない。|ドアをまたぐ・かご内、またはそのように推定された。
BOARDING_SKIP_NOT_IDLE_OUTSIDE|乗車前・見送り|見送り時に安全な待機状態でない|見送り要求時にNav2未終端・経路確認中・WAIT_INITIAL_OPEN以外・車体がドア外でない。|走行所有権や状態の食い違い。
BOARDING_SKIP_INPUT_OR_OUTSIDE_LOST|乗車前・見送り|見送り待機中の安全条件喪失|見送り中に停止mux未確認、scan/pose無効、車体がOUTSIDEでない、未終端ゴールがある。|待機中の位置ずれ・通信途絶。入力不足は先に一時待機へ分岐する場合もある。
BOARDING_SKIP_TIMEOUT|乗車前・見送り|見送り待ちの期限超過|boarding_skip_timeout_sec>0のとき、その時間を超えて待機。|現在は0で無効。乗車見送りの時間上限は設けていない。
LIFT_PREBOARD_DATA_UNAVAILABLE|乗車前・見送り|乗車前のIMU等が準備不足|WAIT_INITIAL_OPEN/WAIT_SKIPでIMU・評価・scan/poseの準備不足。現設定ではpreboard_wait_tickによる一時待機が先に働く。|一時待機を使わない構成、または前段の判定後に条件が変化する場合。
LIFT_IMU_UNAVAILABLE_DURING_BOARDING|入室・乗車停止|入室中のIMU準備喪失|ENTERINGまたはWAIT_BOARD_STOPでIMU監視のfresh/calibrated/有効状態を失う。|入室中のIMU途絶・再校正・監視ノード再起動。
BOARD_BODY_STOP_TIMEOUT|入室・乗車停止|乗車・静止確認の期限超過|入室Nav2成功後180秒以内に新鮮な入力・車体全体INSIDE・odom静止がそろわない。|目標が手前、AMCLずれ、odom途絶、車体が動く。
ENTRY_RETREAT_EXCEPTION *|入室・乗車停止|入室失敗後の退避処理の例外|Nav2が入室をABORTした後、ドア外への退避判定・要求中に例外。|退避計算・データ処理の異常。
ENTRY_RETREAT_NOT_OUTSIDE|入室・乗車停止|退避成功でもドア外でない|entry_retreatのNav2成功後、車体全体のOUTSIDEが確認できない。|目標許容誤差、位置ずれ、実際に車体が残っている。
LIFT_WAIT_TIMEOUT|閉扉・昇降|乗車後の通算期限超過|乗車・車体停止確認でarmしてから180秒。閉扉・発進・停止・開扉待ち・退出完了前まで共有し、途中で延長しない。|閉扉見逃し、発進未検出、開扉待ち、退出遅延。再閉扉でも期限はリセットしない。
LIFT_CLOCK_REVERSED|閉扉・昇降|ROS時刻が乗車開始より前|乗車後の監視でROS時刻がarm時刻より巻き戻った。|時計のリセット・時刻同期の変化。
LIFT_IMU_STALE|閉扉・昇降|IMU推定状態が古い|一度受信後、推定の受信間隔またはサンプルの古さが1.5秒超。|監視配信停止・生IMU停止・処理遅延。
LIFT_IMU_MISSING|閉扉・昇降|乗車後の新しいIMU未受信|arm後1.5秒超、新しい有効なIMU監視パケットを受信できない。|乗車前の古いパケットしかない、受信切断。
LIFT_IMU_PROTOCOL|IMU入力検査|IMU推定メッセージ形式不正|schemaが整数1でない、monitor_id/frame_idの形式不正、generation/sequence/sample_sequenceの型不正。|別ノード・異なる形式・壊れたパケット。
LIFT_IMU_INVALID_TIME|IMU入力検査|IMUサンプル時刻の値不正|stamp/ageが数値でない・非有限・stamp<=0・age<0。|無効な時刻、未初期化データ。
LIFT_IMU_STALE_STAMP|IMU入力検査|IMUサンプルが古い・未来|stampが受信時ROS時刻より0.1秒超未来、またはサンプル古さ/付帯ageが1.5秒超。|時計ずれ、キュー滞留。
LIFT_IMU_SOURCE_CHANGED|IMU入力検査|乗車中にIMU推定の出所が変化|monitor_id、generation、frame_idのいずれかが途中変更。|IMU監視の再起動・再校正・センサframe変更。
LIFT_IMU_CLOCK_REVERSED|IMU入力検査|IMUサンプル時刻が逆転|新しいsequenceなのにstampが前回以下。|時刻逆転、異常なパケット順序。
LIFT_IMU_SAMPLE_GAP|IMU入力検査|IMU推定の連続性喪失|新しいパケットの受信間隔またはsample stamp差が1.5秒超。|推定や生サンプルの長い欠落。
LIFT_IMU_INDETERMINATE|IMU入力検査|IMUが昇降を判断できない|calibratedでない、またはSTOPPED/UP・DOWNの加速・等速・減速以外の状態。|CALIBRATING、IMU_TIMEOUT、INVALID_IMU、UNKNOWN。検出器の90秒上限もUNKNOWNになる。
LIFT_MOTION_WITHOUT_NEW_BASELINE|閉扉・昇降|閉扉後の停止基準なしで動いた|閉扉確定後の新しいSTOPPEDを受ける前に移動状態、または発進段階で期待しない移動状態を受信。|閉扉確定が遅れ、加速・等速から受信した。
LIFT_STOP_WITHOUT_QUALIFIED_MOTION|閉扉・昇降|有効な昇降の証拠なしに停止推定|減速を確認していない、または発進から2秒未満でSTOPPEDを受信。|振動を発進と誤認、短いパルス、減速の欠落。
LIFT_DIRECTION_SEQUENCE_INVALID|閉扉・昇降|上下方向の推定順序が不整合|上昇監視中に下降側の状態を受信する等、現在方向と一致しない。|波形誤分類、加減速の取り違え。
LIFT_MOVED_AFTER_STOP|閉扉・昇降|停止後に再移動推定|WAIT_DESTINATION/READY_EXITでSTOPPED以外を受信。現設定の閉扉中再昇降継続はfalse。|11/29の13:47試行。途中停止・再移動、または停止推定の誤り。
DOOR_OPEN_DURING_LIFT_MOTION|閉扉・昇降|昇降中の開扉判定|WAIT_LIFT_STOPでOPEN、かつlift_exit_door_after_stop=falseの場合だけ。|現設定trueではこの理由で停止しない。
LIFT_OWNER_FINISHED_BEFORE_BODY_EXIT|退出・停止確認|車体退出前に制御が終了扱い|LiftCycleが活動中なのに上位制御operation_finished=true。|処理状態の不整合。終了＝車体退出成功と誤認しないための防御。
LIFT_EXIT_AUTHORIZATION_LOST|退出・停止確認|退出許可の条件を喪失|EXITING/WAIT_EXIT_STOPでcan_exit=false。IMU停止・鮮度・承認・行程期限・停止後開扉の記憶を確認。|IMU不調、再閉扉による行程変更、180秒上限など。直前に別理由で停止することもある。
EXIT_BODY_STOP_TIMEOUT|退出・停止確認|退出・静止確認の期限超過|退出Nav2成功から180秒以内に入力有効・全車体OUTSIDE・odom静止がそろわない。|敷居に残る、自己位置ずれ、odom欠測。先に乗車後の通算180秒が尽きる場合もある。
OWNER_STOPPED|連動状態|上位停止を昇降状態へ反映|既にstop_activeのとき活動中のLiftCycleをFAULTへ。|独立した最初の停止原因ではない。最初の原因はsafety.reasonを見る。
ACTIVE_MAP_CHANGED_OR_MISMATCHED|地図切替|活動中の地図が不一致|verify_active_map=trueかつswitch_map_after_exit=falseで、限定した活動段階に別の/mapが来る。|現在の退出後切替trueではこの分岐は使わない。
EXIT_MAP_SWITCH_FAILED *|地図切替|退出後の地図切替失敗|開始時の車体退出・停止・Nav2終端未確認、座標変換失敗、切替中に静止を失う、サービス失敗/内容不一致/例外、または切替開始から30秒。|LoadMap応答欠測、初期姿勢サービス欠測、AMCL/TF不一致、costmap消去や通常設定復帰待ちが解消しない。
ARRIVAL_INITIAL_POSE_OUTSIDE_CABIN|退出前切替|初期姿勢が到着かご内に収まらない|退出前地図切替の初期姿勢で車体footprintがかご外へはみ出す。|switch_map_before_exit=true時だけ。現在はfalse。
ARRIVAL_MAP_CHANGED_AFTER_READY|退出前切替|準備後に到着地図が変化|到着側準備完了後に/mapが期待内容と一致しなくなる。|退出前切替用。現在は使わない。
ARRIVAL_MAP_TIMEOUT_OR_STOP_EVIDENCE_LOST|退出前切替|到着切替の時間・静止条件喪失|30秒超、退出許可喪失、車体静止未確認、別のactive goal。|退出前切替用。現在は使わない。
ARRIVAL_MAP_FAILED *|退出前切替|到着切替処理の例外|退出前の地図・姿勢・costmapサービス等で例外。|退出前切替用。現在は使わない。
ARRIVAL_HOLD_AUTHORIZATION_LOST|退出前切替|到着側待機の許可条件喪失|ARRIVAL_HOLD中にcan_exit=false。|manual/map_only/preview等の退出前切替用。現在は使わない。
BANK_APPROACH_LEFT_OUTSIDE|複数基|接近中にドア外の余裕を失う|接近・譲り待ち中、車体頂点がドア手前0.3m以上外に収まらない。|複数基モードだけ。現在は無効。
BANK_APPROACH_NOT_OUTSIDE|複数基|接近到達時にドア外でない|接近ゴール成功後に車体全体OUTSIDEを確認できない。|複数基モードだけ。
BANK_ARRIVAL_TIMEOUT|複数基|到着エレベーター待ち超過|WAIT_ARRIVALでbank_wait_timeout超。|複数基モードだけ。bank.yamlの期限。
BANK_DOOR_OBSERVATION_LOST|複数基|接近中のドア観測喪失|接近・譲り中にドア入力が無効・未受信・古い。|複数基モードだけ。
BANK_GEOMETRY_OR_OUTSIDE_INVALID|複数基|選択号機の形状・位置不整合|号機選択後に幾何が無効、または車体全体がそのドア外でない。|複数基モードだけ。
BANK_OPEN_RECONFIRM_TIMEOUT|複数基|接近後の再開扉確認待ち超過|接近後に新鮮な開扉や開始条件がそろわずbank_wait_timeout超。|複数基モードだけ。
BANK_YIELD_CANCEL_TIMEOUT|複数基|譲るためのNav2取消が未完了|譲り開始から3秒超、未終端の接近ゴールが残る。|複数基モードだけ。
BANK_YIELD_INPUT_OR_STOP_ROUTE_LOST|複数基|譲り待ちの入力・停止経路喪失|譲り待ち中のscan/pose無効またはmux未確認。|複数基モードだけ。
BANK_YIELD_TIMEOUT|複数基|譲り待ち超過|譲り開始からbank_wait_timeout超。|複数基モードだけ。
SWEEP_MONITOR_RESTARTED|追加軌道監視|軌道監視ノードの再起動|走行中に評価器boot_idが変化。|sweep_monitor_enabled=trueのみ。現在false。
SWEEP_GOAL_BLOCKED|追加軌道監視|目標で車体が収まらない|有効な観測でGOAL_BODY系のBLOCKED評価。|現在false。
SWEEP_NEAR_PATH_BLOCKED|追加軌道監視|近い経路に障害|走行軌道の近傍0.65m以内で影響を検出。|現在false。
SWEEP_EVALUATION_TIMEOUT|追加軌道監視|軌道評価の配信途絶|走行開始猶予1.5秒後、評価なし/0.6秒超古い。|現在false。
SWEEP_EVALUATION_UNAVAILABLE|追加軌道監視|軌道評価が判断不能|判断不能が0.5秒以上継続。|現在false。
SWEEP_FAR_BLOCKED_PERSISTENT|追加軌道監視|遠方障害が解消しない|再計画猶予中の遠方BLOCKEDが3秒継続。|現在false。
LIFT_EVALUATION_UNAVAILABLE|追加軌道監視|乗降中の軌道監視準備喪失|入室後・昇降待ち・退出停止等でsweep_admission_ready=false。|sweep_monitor_enabled=trueのみ。現在false。
EXPERIMENT_TIMEOUT|研究設定|実験用の時間上限|研究記録が活動し、experiment_timeout_sec>0の時間を超過。|現在0、研究記録も未設定。
MANUAL_STOP|操作|停止ボタン・手動stop|操作者が停止要求を出す。|意図した停止。
OPERATOR_TAKEOVER|操作|自動制御から手動へ引継ぎ|一時待機から明示の手動引継ぎを行う際、自動制御を終了状態へする。|意図した引継ぎ。許可条件成立後だけ専用停止ロックを解放。
SHUTDOWN|操作|活動中の制御終了|乗降・走行などを所有している制御へ終了要求。何も所有しない待機ノードの終了は新しい停止ロックを発行しない。|Ctrl+C、GUIの制御終了。異常停止と区別。
'''


def collect():
    calls, codes, hashes = [], {}, {}
    for p in sorted(PACKAGE.glob('*.py')):
        text = p.read_text()
        tree = ast.parse(text)
        rel = str(p.relative_to(ROOT))
        hashes[rel] = hashlib.sha256(p.read_bytes()).hexdigest()
        parents = {child: node for node in ast.walk(tree) for child in ast.iter_child_nodes(node)}
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call) or not isinstance(node.func, ast.Attribute):
                continue
            if node.func.attr not in ('request_motion_stop', 'fail', 'fail_arrival', 'fail_exit_map_switch'):
                continue
            parent, function, guards = node, None, []
            while parent in parents:
                child = parent
                parent = parents[parent]
                if isinstance(parent, ast.FunctionDef) and function is None:
                    function = parent.name
                if isinstance(parent, ast.If):
                    guards.append(dict(test=ast.unparse(parent.test), branch='then' if child in parent.body else 'else_or_elif'))
            arg = node.args[0] if node.args else None
            row = dict(file=rel, line=node.lineno, function=function, method=node.func.attr,
                       argument=ast.unparse(arg) if arg else '<default>', syntactic_if_ancestors=guards)
            calls.append(row)
            value = arg.value if isinstance(arg, ast.Constant) and isinstance(arg.value, str) else (
                arg.left.value.strip()+' *' if isinstance(arg, ast.BinOp)
                and isinstance(arg.left, ast.Constant) and isinstance(arg.left.value, str) else '')
            if re.match(r'^[A-Z][A-Z0-9_]*( |$)', value):
                codes.setdefault(value, []).append(row)
        if p.name == 'lift_cycle.py':
            for node in ast.walk(tree):
                if (isinstance(node, ast.Raise) and isinstance(node.exc, ast.Call)
                        and isinstance(node.exc.func, ast.Name) and node.exc.func.id == 'ValueError'
                        and node.exc.args and isinstance(node.exc.args[0], ast.Constant)):
                    code = node.exc.args[0].value
                    if isinstance(code, str) and code.startswith('LIFT_'):
                        codes.setdefault(code, []).append(dict(file=rel, line=node.lineno))
        if p.name == 'sweep_protocol.py':
            for node in ast.walk(tree):
                if (isinstance(node, ast.Return) and isinstance(node.value, ast.Constant)
                        and isinstance(node.value.value, str) and node.value.value.startswith('SWEEP_')):
                    codes.setdefault(node.value.value, []).append(dict(file=rel, line=node.lineno))
    return calls, codes, hashes


def applicability(code):
    if code.startswith('BANK_'):
        return '現在OFF（複数基）'
    if code.startswith('ARRIVAL_'):
        return '現在OFF（退出前切替）'
    if code.startswith('SWEEP_') or code == 'LIFT_EVALUATION_UNAVAILABLE':
        return '現在OFF（追加軌道監視）'
    if code in ('ACTIVE_MAP_CHANGED_OR_MISMATCHED', 'DOOR_OPEN_DURING_LIFT_MOTION',
                'BOARDING_SKIP_TIMEOUT', 'EXPERIMENT_TIMEOUT'):
        return '現在OFF（条件・設定）'
    if code in ('MANUAL_STOP', 'OPERATOR_TAKEOVER', 'SHUTDOWN'):
        return '操作による停止'
    if code == 'OWNER_STOPPED':
        return '既存停止への連動'
    if code == 'LIFT_PREBOARD_DATA_UNAVAILABLE':
        return '通常は先に一時待機'
    return '現設定の自動停止候補'


def main():
    calls, codes, hashes = collect()
    descriptions = {}
    for line in DESCRIPTIONS.strip().splitlines():
        code, category, title, trigger, example = line.split('|')
        descriptions[code] = dict(category=category, title=title, trigger=trigger, example=example)
    assert set(codes) == set(descriptions), dict(missing=set(codes)-set(descriptions), extra=set(descriptions)-set(codes))
    cfg_path = ROOT/'config/profiles/nakanoshima/entry.local.yaml'
    cfg = yaml.safe_load(cfg_path.read_text())['elevator_entry_map_diff']['ros__parameters']
    assert cfg['switch_map_after_exit'] and not cfg['switch_map_before_exit']
    assert cfg['preboard_data_wait_enabled'] and cfg['stop_latching_enabled']
    assert not cfg.get('sweep_monitor_enabled', False) and not cfg.get('elevator_bank_config')
    assert cfg['lift_exit_door_after_imu_stop'] and cfg['lift_auto_exit_after_stop_open']
    assert cfg['boarding_skip_timeout_sec'] == 0 and cfg.get('experiment_timeout_sec', 0) == 0
    for name in ('config/profiles/nakanoshima/entry.local.yaml',
                 'config/profiles/nakanoshima/site.yaml', 'config/profiles/nakanoshima/imu.local.yaml'):
        hashes[name] = hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    for p in sorted((ROOT/'src/elevator_imu_monitor/elevator_imu_monitor').glob('*.py')):
        hashes[str(p.relative_to(ROOT))] = hashlib.sha256(p.read_bytes()).hexdigest()
    catalog = [dict(code=code, applicability=applicability(code), **descriptions[code], sites=codes[code])
               for code in sorted(codes)]
    counts = dict(Counter(c['applicability'] for c in catalog))
    automatic = [c for c in catalog if c['applicability'] == '現設定の自動停止候補']
    result = dict(profile='nakanoshima', scope='Current disk source, not a query of running processes. Robot-side Nav2/driver/hardware stops and uncaught-process crashes are outside the named-code count.',
                  count_definition='Distinct named stop-reason families; repeated call sites merged; variable exception/detail suffixes merged as *. Not a count of independent hardware safety devices or predicted failures.',
                  named_reason_families=len(catalog), stop_call_sites=len(calls),
                  counts=counts, automatic_categories=dict(Counter(c['category'] for c in automatic)),
                  notes=['The code can also forward a generic KeyError/TypeError/ValueError message for malformed lift packets; these arbitrary strings are not additional enumerated named codes.',
                         'Current applicability is reviewed for configuration, not a formal proof of runtime reachability. Earlier guards may stop first or route into waiting.'],
                  catalog=catalog)
    (OUT/'catalog.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    (OUT/'source_sha256.json').write_text(json.dumps(hashes, indent=2)+'\n')
    (OUT/'call_sites.json').write_text(json.dumps(calls, ensure_ascii=False, indent=2)+'\n')
    with (OUT/'stop_conditions.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['理由コード（*は付帯詳細）', '現在の適用', '分類', '説明', '発生条件', '想定例', 'コード箇所'])
        for c in catalog:
            writer.writerow([c['code'], c['applicability'], c['category'], c['title'], c['trigger'], c['example'],
                             ' / '.join(s['file']+':'+str(s['line']) for s in c['sites'])])
    lines = ['2026-12-01 エレベーター安全停止条件：全理由一覧',
             '対象：/home/koko-chan-nuc/kuwa_ws2 の現在のソースとnakanoshima設定。\n',
             f'名前付き停止理由 {len(catalog)}系列、停止・FAULTへの呼出箇所 {len(calls)}。',
             '同じコードの複数出現・例外文言の違いは1系列として集計。\n',
             *[f'{k}：{v}' for k, v in counts.items()], '',
             '注意：現在の設定で使う自動停止候補は、実際に毎回起こるという意味ではない。',
             '乗車前の入力不足は一時待機が先に働く場合がある。最初の停止理由はsafety.reasonを見る。',
             '任意の例外文言、起動時設定拒否、Nav2/駆動/ハードウェア独自の停止は下記件数に含めない。\n']
    for index, c in enumerate(catalog, 1):
        lines.extend([f'{index:02d}. {c["code"]} [{c["applicability"]}]',
                      c['category']+'：'+c['title'], '発生条件：'+c['trigger'], '想定例：'+c['example'],
                      '実装：'+' / '.join(s['file']+':'+str(s['line']) for s in c['sites']), ''])
    (OUT/'all_conditions.txt').write_text('\n'.join(lines)+'\n')
    print(json.dumps(dict(named_reason_families=len(catalog),stop_call_sites=len(calls),counts=counts,
                          automatic_categories=result['automatic_categories']),ensure_ascii=False,indent=2))


if __name__ == '__main__':
    main()
