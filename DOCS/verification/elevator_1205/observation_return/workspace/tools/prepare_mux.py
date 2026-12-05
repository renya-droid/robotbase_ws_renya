"""Copy the robot mux settings into this bundle; never edit the original."""
from pathlib import Path
import yaml
from configure import ROOT, load_site, profile_dir


def prepare():
    site = load_site()
    source = Path(site['robot_workspace']).expanduser() / 'params/real/twist_mux.yaml'
    target = profile_dir() / 'twist_mux.local.yaml'
    if target.exists():
        raise ValueError(f'既存設定を上書きしません: {target}')
    config = yaml.safe_load(source.read_text())
    params = config['twist_mux']['ros__parameters']
    if params.get('use_stamped', False):
        raise ValueError('stamped mux needs a separate reviewed adapter')
    topics, locks = params.setdefault('topics', {}), params.setdefault('locks', {})
    if 'elevator_stop' in topics or 'elevator_stop' in locks:
        raise ValueError('既にelevator_stopがあります。既存設定を確認してください')
    if any(v.get('priority', 0) >= 254 for v in topics.values()):
        raise ValueError('速度入力の優先順位が競合しています')
    if any(v.get('topic') == '/cmd_vel_stop' for v in topics.values()) or any(v.get('topic') == '/elevator_safety_stop' for v in locks.values()):
        raise ValueError('既存のエレベータ停止入力を確認してください')
    topics['elevator_stop'] = dict(topic='/cmd_vel_stop', timeout=.5, priority=254)
    locks['elevator_stop'] = dict(topic='/elevator_safety_stop', timeout=0., priority=254)
    with target.open('x') as stream:
        yaml.safe_dump(config, stream, allow_unicode=True, sort_keys=False)
    print(f'作成しました: {target}\nsite.yaml の mux_config をこの絶対パスへ変更してください。\n既存muxの設定は変更していません。')


if __name__ == '__main__':
    prepare()
