"""Copy a deployment profile on disk only; no ROS connection or motion."""
import argparse
import os

import yaml
from configure import ROOT,profile_paths


def create(name,source='current',mode='map_only',root=ROOT):
    if name=='current' or not name or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in name):
        raise ValueError('新しい環境名を英数字・_・-で指定してください（currentは上書き不可）')
    if mode not in ('map_only','preview','manual','auto'):raise ValueError('退出モードが不正です')
    previous=os.environ.get('ELEVATOR_PROFILE')
    try:
        os.environ['ELEVATOR_PROFILE']=source
        paths=profile_paths(root)
        # Read all inputs first so a missing source leaves no partial profile.
        data={name:p.read_bytes() for name,p in paths.items()}
    finally:
        if previous is None:os.environ.pop('ELEVATOR_PROFILE',None)
        else:os.environ['ELEVATOR_PROFILE']=previous
    target=root/'config/profiles'/name
    target.mkdir(parents=True,exist_ok=False)
    for filename,content in data.items():(target/filename).write_bytes(content)
    entry_path=target/'entry.local.yaml';cfg=yaml.safe_load(entry_path.read_text())
    entry=cfg['elevator_entry_map_diff']['ros__parameters']
    entry.update(arrival_geometry_file='arrival.local.yaml',arrival_exit_mode=mode,
                 lift_auto_exit_after_stop_open=False,
                 switch_map_before_exit=True, switch_map_after_exit=False,
                 exit_map_geometry_file='')
    entry_path.write_text(yaml.safe_dump(cfg,allow_unicode=True,sort_keys=False))
    site_path=target/'site.yaml';site=yaml.safe_load(site_path.read_text())
    site['require_human_destination']=True
    site_path.write_text(yaml.safe_dump(site,allow_unicode=True,sort_keys=False))
    return target


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('name');parser.add_argument('--source',default='current')
    parser.add_argument('--exit-mode',default='map_only',choices=['map_only','preview','manual','auto'])
    args=parser.parse_args()
    print(create(args.name,args.source,args.exit_mode))
