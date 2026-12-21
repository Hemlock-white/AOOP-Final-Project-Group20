#!/usr/bin/env python3
"""Builds config/style_speed_table.yaml (format: session_briefs/00_common.md) from measure_styles.py results.

    build_style_table.py <results/*.json ...> [--assumed assumed.yaml] [--out ../../config/style_speed_table.yaml]
                         [--md table.md]

Per style x terrain cell, pooled over the repeats:
  speed     = terrain metres / terrain seconds (timing from --meas-from of progress, see measure_styles.py);
              0.0 (cannot traverse) if every run failed (a timeout still counts as moving).
  fail_rate = failures / terrain metres (per 1 m, capped at 1); failure = fall (tilt > 45 deg), stuck
              (< 5 cm in 15 s) or a leg folded by the IK. A timeout (slow but still moving) is no failure.
Cells without results keep the --assumed table's values with source: assumed.
"""
import argparse
import json
import os
from collections import defaultdict

STYLES = ['fast', 'normal', 'steady', 'careful']
TERRAINS = ['smooth', 'bumpy', 'rough', 'slippery', 'soft', 'slope']
FAILS = ('fall', 'stuck', 'ik_fold')


def load_assumed(path):
    """tiny reader for the flow-style YAML of the shared format (no PyYAML needed)"""
    out = {'speed': {}, 'fail_rate': {}}
    if not path:
        return out
    sect = None
    for line in open(path):
        s = line.split('#')[0].rstrip()
        if not s:
            continue
        if not s.startswith(' '):
            sect = s.rstrip(':') if s.endswith(':') else None
            continue
        if sect in out and '{' in s:
            style, body = s.strip().split(':', 1)
            cells = body.strip().strip('{}').split(',')
            out[sect][style] = {k.strip(): float(v) for k, v in (c.split(':') for c in cells)}
    return out


def cell_stats(runs):
    m = sum(r['terrain_m'] for r in runs)
    sec = sum(r['terrain_m'] / r['speed_terrain'] for r in runs if r['speed_terrain'] and r['terrain_m'] > 0)
    fails = sum(r['outcome'] in FAILS for r in runs)
    done = sum(r['outcome'] == 'done' for r in runs)
    return {
        'n': len(runs), 'done': done, 'fails': fails, 'terrain_m': m,
        'speed_raw': m / sec if sec > 0 else 0.,
        'speed': round(m / sec, 4) if sec > 0 and fails < len(runs) else 0.0,
        'fail_rate': round(min(1., fails / m), 3) if m > 0 else (1.0 if fails else 0.0),
        'outcomes': ','.join(r['outcome'] for r in runs),
        'lat': max(abs(r['lateral']) for r in runs), 'tilt': max(r['max_tilt_deg'] for r in runs),
        'q3sat': max(r['joints']['q3']['sat_pct'] for r in runs),
        'q4sat': max(r['joints']['q4']['sat_pct'] for r in runs),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('results', nargs='+')
    ap.add_argument('--assumed', default='')
    here = os.path.dirname(os.path.abspath(__file__))
    ap.add_argument('--out', default=os.path.join(here, '..', '..', 'config', 'style_speed_table.yaml'))
    ap.add_argument('--md', default='')
    a = ap.parse_args()
    runs = defaultdict(list)
    for f in a.results:
        for r in json.load(open(f)):
            if r.get('request', r['style']) == r['style']:          # tuning variants are not table entries
                runs[(r['style'], r['terrain'])].append(r)
    assumed = load_assumed(a.assumed)
    speed, fail, src, stats = {}, {}, {}, {}
    for s in STYLES:
        speed[s], fail[s], src[s] = {}, {}, {}
        for t in TERRAINS:
            if runs.get((s, t)):
                st = stats[(s, t)] = cell_stats(runs[(s, t)])
                speed[s][t], fail[s][t], src[s][t] = st['speed'], st['fail_rate'], 'measured'
            else:
                speed[s][t] = assumed['speed'].get(s, {}).get(t, 0.0)
                fail[s][t] = assumed['fail_rate'].get(s, {}).get(t, 0.0)
                src[s][t] = 'assumed'

    def row(d, s, fmt):
        return '  %-8s {%s}' % (s + ':', ', '.join('%s: %s' % (t, fmt(d[s][t])) for t in TERRAINS))

    lines = [
        '# Style speed table (format: session_briefs/00_common.md), written by test/sim/build_style_table.py',
        '# measured: Gazebo, gait_test.launch qdot_limit:=8, measure_styles.py (3 runs, 2 m, 100 s timeout),',
        '#   worlds/terrain_<class>.world; speed = pooled terrain speed at the style\'s nominal command,',
        '#   0.0 if every run failed; fail_rate = (falls + stuck + folded legs) per terrain metre, capped at 1.',
        '#   With 3 runs a zero fail_rate only means no failure in a few metres.',
        '# assumed: session A\'s assumed values (ml/speed_table.yaml) for cells not yet measured.',
        '# Idealisations: see session_briefs/notes_B_gaits.md (effort clip without torque-speed curve, ODE contact).',
        'cell_size: 0.25',
        'styles: [%s]' % ', '.join(STYLES),
        'terrains: [%s]' % ', '.join(TERRAINS),
        'switch_time: 2.0',
        'speed:'] + [row(speed, s, lambda v: '%.3f' % v) for s in STYLES] + [
        'fail_rate:'] + [row(fail, s, lambda v: '%.3f' % v) for s in STYLES] + [
        'source:'] + [row(src, s, str) for s in STYLES]
    with open(a.out, 'w') as f:
        f.write('\n'.join(lines) + '\n')
    print('wrote', os.path.normpath(a.out))
    md = ['| terrain | style | runs (outcomes) | terrain m | speed m/s (raw) | fail /m | max lat m | max tilt ° | q3/q4 sat % |',
          '|---|---|---|---|---|---|---|---|---|']
    for t in TERRAINS:
        for s in STYLES:
            if (s, t) in stats:
                st = stats[(s, t)]
                md.append('| %s | %s | %d (%s) | %.2f | %.3f (%.3f) | %.3f | %.2f | %.1f | %.0f/%.0f |' % (
                    t, s, st['n'], st['outcomes'], st['terrain_m'], st['speed'], st['speed_raw'], st['fail_rate'],
                    st['lat'], st['tilt'], st['q3sat'], st['q4sat']))
    text = '\n'.join(md)
    print(text)
    if a.md:
        open(a.md, 'w').write(text + '\n')


if __name__ == '__main__':
    main()
