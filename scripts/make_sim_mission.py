#!/usr/bin/env python3
"""シミュレーター用の対応表（markers.csv）とミッションファイル（mission.yaml）を作る。

  python3 scripts/make_sim_mission.py ~/trc2027/missions/sim         # 既定（東から 90° の向きでスタート）
  python3 scripts/make_sim_mission.py /tmp/m --heading-deg 200
  ./scripts/sim_view.sh layout:=checkpoints mission:=$HOME/trc2027/missions/sim/mission.yaml

  python3 scripts/make_sim_mission.py ~/trc2027/missions/trc --course trc       # 鳥取ローバーチャレンジ想定
  python3 scripts/make_sim_mission.py ~/trc2027/missions/trc_full --course trc_full   # ＋斜面の上の俯瞰撮影地点

マーカーの位置は仮想フィールドの配置（fake_world.COURSES）と同じ。
trc / trc_full では、本番で座標が配られるのは CP1 の 1 組だけの想定。残りのマーカーは
「おおよその領域」から探して位置を求める（まだ作っていない）ので、ここでは本当の位置を対応表に入れている。
ゴールも、本番では画像から推定する（まだ作っていない）。ここでは本当の位置を goal に入れている。
緯度・経度は、にせの GNSS と同じ基準点（lat0, lon0）とスタートの向きから計算する。
本番では、運営から配られる対応表（csv）を markers_csv に指定し、route を書き換えて使う。
"""

import argparse
import math
import os
import sys

DEFAULT_LAT0, DEFAULT_LON0 = 35.5400, 134.2300      # fake_sensors_node の既定


def write_sim_mission(out_dir: str, heading_deg: float = 90.0, lat0: float = DEFAULT_LAT0,
                      lon0: float = DEFAULT_LON0, course: str = 'checkpoints', search: bool = False,
                      goal_area: bool = False, area_offset: float = 3.0, area_radius: float = 8.0) -> str:
    """search=True：本番と同じく、対応表には CP1 の 1 組だけを入れ、ほかのチェックポイントは
    「おおよその領域」（本当の中点から area_offset m 以内にずらした中心・半径 area_radius m）、
    ゴールはマーカーの ID だけ（goal_area=True なら、おおよその領域も）を書く。マーカーはカメラで探す。
    """
    import numpy as np
    from trc_localization import fake_course
    from trc_localization import fake_world as fw
    spec = fake_course.get_course(course)
    rng = np.random.default_rng(sum(map(ord, course)) if not course.startswith('random:')
                                else 500 + int(course.split(':')[1]))      # 同じコースなら同じ領域

    def offset(p, r):
        a, d = rng.uniform(0, 2 * math.pi), r * math.sqrt(rng.uniform(0, 1))
        return p[0] + d * math.cos(a), p[1] + d * math.sin(a)
    if 'heading_deg' in spec:                          # 乱数のコースは、スタートの向きもコースが決める
        heading_deg = spec['heading_deg']
    os.makedirs(out_dir, exist_ok=True)
    h0 = math.radians(heading_deg)
    csv_path = os.path.join(out_dir, 'markers.csv')
    with open(csv_path, 'w', encoding='utf-8') as f:
        f.write('id, 緯度, 経度\n')
        known = {11, 12} if search and 11 in spec['markers'] else set(spec['markers'])   # 本番は CP1 の 1 組だけ
        for mid, (x, y) in sorted(spec['markers'].items()):
            if mid not in known:
                continue
            lat, lon = fw.map_to_latlon(x, y, lat0, lon0, h0)
            f.write(f'{mid}, {lat:.8f}, {lon:.8f}\n')
    lines = ['# シミュレーター用（scripts/make_sim_mission.py で作成）',
             f'# コース：{course}、スタートの向き：東から {heading_deg:.0f}°、基準点 {lat0}, {lon0}']
    for line in spec.get('info', []):
        lines.append(f'# {line}')
    if search:
        lines += ['# 本番と同じく、座標が分かるのは CP1 の 1 組だけ。ほかのチェックポイントはおおよその領域の中を、',
                  '# ゴールはマーカーの ID だけを手がかりに、カメラで探す']
    elif course != 'checkpoints':
        lines += ['# 注意：本番で座標が配られるのは CP1 の 1 組だけ。ほかのマーカーとゴールは本当の位置を入れている',
                  '#       （探す場合は make_sim_mission.py --search）']
    lines += ['markers_csv: markers.csv']
    if spec.get('order'):
        lines.append(f'order: {spec["order"]}')
    lines.append('route:')
    for step in spec['route']:
        if 'checkpoint' in step:
            a, b = step['checkpoint']
            lines.append(f'  - checkpoint: [{a}, {b}]')
            if a not in known:
                pa, pb = spec['markers'][a], spec['markers'][b]
                c = offset(((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2), area_offset)
                lat, lon = fw.map_to_latlon(*c, lat0, lon0, h0)
                lines.append(f'    area: [{lat:.8f}, {lon:.8f}]')
                lines.append(f'    radius: {area_radius:.0f}')
        elif 'goal_map' in step:
            if search:
                lines.append(f'  - goal: {{id: {fake_course.GOAL_ID}}}')
                if goal_area:
                    c = offset(step['goal_map'], 2 * area_offset)
                    lat, lon = fw.map_to_latlon(*c, lat0, lon0, h0)
                    lines[-1] = (f'  - goal: {{id: {fake_course.GOAL_ID}, area: [{lat:.8f}, {lon:.8f}], '
                                 f'radius: {2 * area_radius:.0f}}}')
            else:
                lat, lon = fw.map_to_latlon(*step['goal_map'], lat0, lon0, h0)
                lines.append(f'  - goal: [{lat:.8f}, {lon:.8f}]')
            lines.append('    standoff: 1.2')
        else:
            lat, lon = fw.map_to_latlon(*step['latlon_map'], lat0, lon0, h0)
            lines.append(f'  - latlon: [{lat:.8f}, {lon:.8f}]')
        lines.append(f'    name: {step["name"]}')
    if spec.get('field'):                              # 競技フィールドの角（この外には出ない）
        (x0, x1), (y0, y1) = spec['field']
        lines.append('field:')
        for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            lat, lon = fw.map_to_latlon(x, y, lat0, lon0, h0)
            lines.append(f'  - [{lat:.8f}, {lon:.8f}]')
    yaml_path = os.path.join(out_dir, 'mission.yaml')
    with open(yaml_path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    return yaml_path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out_dir')
    ap.add_argument('--heading-deg', type=float, default=90.0, help='sim_test の heading_deg と同じ値にする')
    ap.add_argument('--lat0', type=float, default=DEFAULT_LAT0)
    ap.add_argument('--lon0', type=float, default=DEFAULT_LON0)
    ap.add_argument('--course', default='checkpoints',
                    help='checkpoints（小さな試験コース）/ trc（鳥取ローバーチャレンジ想定）/ trc_full（＋俯瞰撮影地点）/ trc_auto（同じ寄り道を経由地点なしで）/ trc_shuffled（順番ばらばら → 自動で並べ替え）/ random:N（乱数のコース N。スタートの向きもコースが決めるので --heading-deg は使わない）')
    ap.add_argument('--search', action='store_true',
                    help='本番と同じく、CP1 以外のマーカーとゴールの位置を書かず、カメラで探す')
    ap.add_argument('--goal-area', action='store_true', help='--search のとき、ゴールにおおよその領域も書く')
    a = ap.parse_args()
    path = write_sim_mission(os.path.expanduser(a.out_dir), a.heading_deg, a.lat0, a.lon0, a.course,
                             search=a.search, goal_area=a.goal_area)
    print(f'作りました: {path}')
    print(open(path, encoding='utf-8').read())
    return 0


if __name__ == '__main__':
    sys.exit(main())
