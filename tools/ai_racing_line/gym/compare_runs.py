#!/usr/bin/env python3
"""Compare the Gym runs of run_gym_suite.py: one table (RESULTS.md, results.json) and one figure (results.png).

  python3 compare_runs.py ~/ga_gym_results/<date-time>

Verdict per run against its prediction (written before the run):
  clean   = finished all laps, 0 collisions, max XTE <= 0.30 m, front clearance >= 0.25 m, PP never stopped
  FAIL    = DNF (PP stopped -> car stood still, or timeout) or a collision
  marginal = finished but XTE or clearance outside the limits above
"""
import json
import sys
from pathlib import Path


def verdict(s):
    if s.get('status') in ('missing_line', 'no_summary', 'gym_failed'):
        return 'not run'
    if s.get('status') == 'stopped_by_user':
        return 'stopped'                     # Ctrl-C: not a result either way
    if s.get('status') == 'aborted':
        return 'aborted'                     # Gym / PP process ended early: a tooling problem, not a driving result
    if s.get('status') != 'finished' or (s.get('collisions') or 0) > 0:
        return 'FAIL'
    if (s.get('xte_max_m') or 9) > 0.30 or (s.get('clearance_front_min_m') or 0) < 0.25 \
            or s.get('pp_stop_reason_ticks'):
        return 'marginal'
    return 'clean'


def matches(v, pred):
    p = pred.lower()
    if v in ('not run', 'stopped', 'aborted'):
        return '-'
    if p.startswith('fail'):
        return 'yes' if v == 'FAIL' else 'NO'
    if p.startswith('marginal'):                 # 16 Dec: a run predicted at the edge (XTE 0.3-0.4 m)
        return 'yes' if v == 'marginal' else 'NO'
    return 'yes' if v == 'clean' else 'NO'


def main():
    out = Path(sys.argv[1]).expanduser()
    rows = []
    for f in sorted(out.glob('*/summary.json')):
        s = json.loads(f.read_text())
        s.setdefault('run', f.parent.name)
        s['verdict'] = verdict(s)
        s['prediction_held'] = matches(s['verdict'], s.get('predict', ''))
        rows.append(s)
    (out / 'results.json').write_text(json.dumps(rows, indent=1))
    lines = [f'# GA Gym suite results ({out.name})', '',
             'Flying lap = mean of laps 2..N (lap 1 = standing start). Verdict: clean / marginal / FAIL '
             '(compare_runs.py). Prediction = written before the run from the offline closed-loop model.', '',
             '| Run | Track | v_max | Delay s | PP comp s | Status | Laps | Flying lap s | Max XTE m | Front clr m | '
             'Collisions | Verdict | Predicted | Held |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for s in rows:
        pp = s.get('pp') or {}
        lines.append(f"| {s['run']} | {s.get('track', '')} | {pp.get('v_max', '')} | {s.get('delay_s', '')} | "
                     f"{s.get('pp_steer_delay_s', '')} | {s.get('status')} | {s.get('laps', '')} | "
                     f"{s.get('flying_lap_mean_s', '')} | {s.get('xte_max_m', '')} | "
                     f"{s.get('clearance_front_min_m', '')} | {s.get('collisions', '')} | **{s['verdict']}** | "
                     f"{s.get('predict', '')} | {s['prediction_held']} |")
    pairs = {}
    for s in rows:
        n = s['run']
        for k in ('-ga-', '-tum-', '-dga-'):
            if k in n:
                pairs.setdefault(n.replace(k, '-X-'), {})[k.strip('-')] = s
    lines += ['', '## Same conditions, different line', '', '| Condition | GA | TUM | delay-aware GA |',
              '|---|---|---|---|']
    for cond, d in pairs.items():
        def cell(k):
            s = d.get(k)
            return '' if s is None else f"{s.get('flying_lap_mean_s')} s ({s['verdict']})"
        lines.append(f'| {cond} | {cell("ga")} | {cell("tum")} | {cell("dga")} |')
    (out / 'RESULTS.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    if plotting_available():
        _plot(rows, out / 'results.png')
        print(f'\nwrote {out / "RESULTS.md"}, results.json, results.png')
    else:
        print(f'\nwrote {out / "RESULTS.md"}, results.json (no figure: matplotlib does not import in this Python)')


def plotting_available():
    """matplotlib importable without crashing? Tested in a quiet subprocess: on the team laptop the system
    matplotlib (apt, built for NumPy 1) aborts with a long NumPy-2 traceback inside the venv."""
    import subprocess
    r = subprocess.run([sys.executable, '-c', 'import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot'],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return r.returncode == 0


def _plot(rows, png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 2, figsize=(14, 0.45 * len(rows) + 2))
    names = [s['run'] for s in rows]
    col = {'clean': 'tab:green', 'marginal': 'tab:orange', 'FAIL': 'tab:red', 'not run': '0.7', 'stopped': '0.7', 'aborted': '0.7'}
    c = [col[s['verdict']] for s in rows]
    lap = [s.get('flying_lap_mean_s') or 0 for s in rows]
    xte = [s.get('xte_max_m') or 0 for s in rows]
    axs[0].barh(names, lap, color=c)
    axs[0].set_xlabel('flying lap (s); red = FAIL / DNF')
    axs[0].invert_yaxis()
    axs[1].barh(names, xte, color=c)
    axs[1].axvline(0.4, color='tab:red', ls='--', lw=1, label='PP stop rule 0.4 m')
    axs[1].axvline(0.3, color='tab:orange', ls=':', lw=1, label='clean limit 0.3 m')
    axs[1].set_xlabel('max cross-track error (m)')
    axs[1].invert_yaxis()
    axs[1].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    plt.close(fig)


if __name__ == '__main__':
    main()
