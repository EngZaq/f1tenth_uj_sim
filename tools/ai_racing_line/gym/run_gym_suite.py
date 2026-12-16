#!/usr/bin/env python3
"""One command for all GA Gym runs (SIMULATION ONLY). Starts, for each run, the Gym on the line's track, the shim,
the delay relay, the lap logger and the car's Pure Pursuit (unchanged file; through pp_sim_fast.py above 1.5 m/s);
waits until the logger stops (N laps done, or DNF); stops everything; next run. Then writes the comparison.

  cd ~/f1tenth_sim && python3 tools/ai_racing_line/gym/run_gym_suite.py --car-repo ~/f1tenth_uj_car
  python3 tools/ai_racing_line/gym/run_gym_suite.py --list                  # show the runs, start nothing
  python3 tools/ai_racing_line/gym/run_gym_suite.py --only G2-C-ga-delay    # one run (comma list / prefix*)
  python3 tools/ai_racing_line/gym/run_gym_suite.py --dry-run               # print the commands only

Output: <out>/<run>/{summary.json, ticks.csv, gym.log, shim.log, relay.log, logger.log, pp.log}, then
<out>/RESULTS.md + results.json + results.png (gym/compare_runs.py). Default out: ~/ga_gym_results/<date-time>.
Foxglove is not opened (open_foxglove:=false): no browser tabs pile up. Open https://app.foxglove.dev ->
ws://localhost:8765 yourself if you want to watch.
Every run starts from a fresh Gym (the car on the first point of its line). Ctrl-C stops the current run cleanly and
ends the suite (results so far are kept).
"""
import argparse
import json
import os
import shlex
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
AI = HERE.parent
REPO = HERE.parents[2]
TECH = 'tools/ai_racing_line/results_gym_technical'
HALL = 'tools/ai_racing_line/results'
DGA = 'tools/ai_racing_line/results_dga'
FORM = 'tools/ai_racing_line/results_formula'
MAPS = dict(technical='maps/uj_technical_loop_v1.yaml', hall='reference/real_car/maps_20261210/map_clean.yaml')

PP_B = dict(v_max=1.5, a_lat=1.5, a_accel=0.5, a_brake=1.0)
PP_C = dict(v_max=3.0, a_lat=1.5, a_accel=1.5, a_brake=1.5)


def R(name, track, line, pp, delay, comp, predict, wheelbase=None, speed_csv=None, ctrl='pp', pp_extra='',
      offset=0.0, play=0.0):
    return dict(name=name, track=track, line=line, pp=pp, delay=delay, comp=comp, predict=predict,
                wheelbase=wheelbase, speed_csv=speed_csv, ctrl=ctrl, pp_extra=pp_extra, offset=offset, play=play)


def runs_all():
    """The suite, in order. Predictions are from the offline closed-loop model (closed_loop_check / dga.py),
    written before any of these runs; the Gym confirms or refutes them."""
    r = []
    # 1.5 m/s, no delay (repeat of G2-B, the reference) and with the real delay
    for d, tag in ((0.0, 'nodelay'), (0.26, 'delay')):
        for k, f in (('ga', 'ga_line_B_cap_1p5.csv'), ('tum', 'tum_mincurv_line_B_cap_1p5.csv')):
            r.append(R(f'G2-B-{k}-{tag}', 'technical', f'{TECH}/{f}', PP_B, d, 0.0,
                       'clean, GA faster' if d == 0 else 'clean (XTE <= 0.10 m), GA faster'))
    # 3 m/s: no delay / real delay / real delay + PP compensation 0.25
    for d, comp, tag, pred in ((0.0, 0.0, 'nodelay', 'clean (no delay anywhere)'),
                               (0.26, 0.0, 'delay', 'FAIL: XTE > 0.4 m -> PP stops (both open-loop lines)'),
                               (0.26, 0.25, 'comp', 'clean, XTE ~0.18 m, GA ~0.2 s faster')):
        for k, f in (('ga', 'ga_line_C_3mps_lat1p5.csv'), ('tum', 'tum_mincurv_line_C_3mps_lat1p5.csv')):
            r.append(R(f'G2-C-{k}-{tag}', 'technical', f'{TECH}/{f}', PP_C, d, comp, pred))
    # delay-aware GA lines (dga.py), with the delay they were optimised for
    r.append(R('G3-C-dga-delay', 'technical', f'{DGA}/dga_line_technical_C_delay26_comp00.csv', PP_C, 0.26, 0.0,
               'clean: the only line drivable at 3 m/s with the delay and no compensation'))
    r.append(R('G3-C-dga-comp', 'technical', f'{DGA}/dga_line_technical_C_delay26_comp25.csv', PP_C, 0.26, 0.25,
               'clean, faster than the TUM / GA lines in G2-C-*-comp'))
    # 13 Dec, after the first suite: every *-comp run failed in the Gym (predicted clean). Hypothesis: PP projects
    # the delay with the REAL car's wheelbase 0.26 m, the Gym car's is 0.33 m (offline model with that mismatch:
    # XTE 0.18 -> 0.37 m, clearance 0.33 -> 0.18 m). Control runs: PP told the Gym's 0.33 m.
    for k, f in (('ga', f'{TECH}/ga_line_C_3mps_lat1p5.csv'), ('tum', f'{TECH}/tum_mincurv_line_C_3mps_lat1p5.csv'),
                 ('dga', f'{DGA}/dga_line_technical_C_delay26_comp25.csv')):
        r.append(R(f'G4-C-{k}-comp-wb33', 'technical', f, PP_C, 0.26, 0.25,
                   'clean, XTE ~0.18 m (wheelbase hypothesis)', wheelbase=0.33))
    # the real hall
    for k, f in (('ga', 'ga_line_B_cap_1p5.csv'), ('tum', 'tum_mincurv_line_B_cap_1p5.csv')):
        r.append(R(f'H-B-{k}-delay', 'hall', f'{HALL}/{f}', PP_B, 0.26, 0.0, 'clean, GA faster'))
    r.append(R('H-C-dga-delay', 'hall', f'{DGA}/dga_line_hall_C_delay26_comp00.csv', PP_C, 0.26, 0.0,
               'clean (delay-aware line, 3 m/s)'))
    # 13 Dec evening, after suite 2: the hall comparison at 3 m/s was missing (only the DGA line ran there)
    for k, f in (('ga', f'{HALL}/ga_line_C_3mps_lat1p5.csv'), ('tum', f'{HALL}/tum_mincurv_line_C_3mps_lat1p5.csv')):
        r.append(R(f'H-C-{k}-delay', 'hall', f, PP_C, 0.26, 0.0,
                   'clean but XTE > 0.30 m (offline: GA 0.39, TUM 0.33); slower or less margin than DGA'))
    r += runs_formula()
    r += runs_mpc()
    r += runs_technical()
    return r


def runs_technical():
    """16 Dec: the hard map ('technical', 34 m, bends down to R 1.9 m, narrow) with the CAR's own driver: the car repo's
    pure_pursuit_driver.py (branch zaid/mpc-controller) through pp_sim_fast.py, as PP (today's car), PP with
    steer_delay_s 0.25 (its best), or with -p controller:=mpc (the same file and parameters the car will run; the Gym's
    chain: mpc_delay_s 0.30, mpc_tau_s 0.05 (its servo), mpc_ref_x_m 0 (its pose is the centre of mass), yaw rate from
    /ego_racecar/odom). Line ga_line_D_3mps_lat3, PP's speed profile a_lat 3, accel / brake 2 m/s^2, v_max 2.0 / 2.5 /
    3.0. Every PP stop check (XTE 0.4 m, heading 35 deg) stays on. Defects: the relay adds the 13 Dec steering offset
    +0.03 rad and +/-0.03 rad play. Predictions: mpc.py technical (the car's Tracker driving the offline Gym car)."""
    line = 'tools/ai_racing_line/results_gym_technical/ga_line_D_3mps_lat3.csv'
    mpc = ('-p controller:=mpc -p mpc_delay_s:=0.30 -p mpc_tau_s:=0.05 -p mpc_ref_x_m:=0.0 '
           '-p yaw_rate_topic:=/ego_racecar/odom')
    pred = {
        'T-2.0-pp': 'clean 17.05 s, XTE 0.23', 'T-2.0-pp-comp': 'clean 16.83 s, XTE 0.07',
        'T-2.0-mpc': 'clean 16.78 s, XTE 0.07', 'T-2.5-pp': 'FAIL: XTE stop (0.43)',
        'T-2.5-pp-comp': 'clean 13.68 s, XTE 0.18', 'T-2.5-mpc': 'clean 13.43 s, XTE 0.08',
        'T-3.0-pp': 'FAIL: XTE stop (0.48)', 'T-3.0-pp-comp': 'FAIL: XTE stop, wall',
        'T-3.0-mpc': 'clean 11.72 s, XTE 0.11', 'T-2.0-pp-comp-defects': 'marginal 17.75 s, XTE 0.40',
        'T-2.0-mpc-defects': 'clean 16.95 s, XTE 0.12, offset found +0.03',
        'T-3.0-pp-comp-defects': 'FAIL: XTE stop (0.56)', 'T-3.0-mpc-defects': 'clean 11.93 s, XTE 0.15, offset +0.03',
        'T-2.0-shadow': 'marginal: the T-2.0-pp laps (MPC only computes; 16 Dec Gym: 17.16 s, XTE 0.29)'}
    out = []
    for v in (2.0, 2.5, 3.0):
        pp = dict(v_max=v, a_lat=3.0, a_accel=2.0, a_brake=2.0)
        out += [R('T-%.1f-pp' % v, 'technical', line, pp, 0.26, 0.0, pred['T-%.1f-pp' % v], wheelbase=0.33),
                R('T-%.1f-pp-comp' % v, 'technical', line, pp, 0.26, 0.25, pred['T-%.1f-pp-comp' % v], wheelbase=0.33),
                R('T-%.1f-mpc' % v, 'technical', line, pp, 0.26, 0.0, pred['T-%.1f-mpc' % v], wheelbase=0.33,
                  pp_extra=mpc)]
    for v in (2.0, 3.0):
        pp = dict(v_max=v, a_lat=3.0, a_accel=2.0, a_brake=2.0)
        out += [R('T-%.1f-pp-comp-defects' % v, 'technical', line, pp, 0.26, 0.25, pred['T-%.1f-pp-comp-defects' % v],
                  wheelbase=0.33, offset=0.03, play=0.03),
                R('T-%.1f-mpc-defects' % v, 'technical', line, pp, 0.26, 0.0, pred['T-%.1f-mpc-defects' % v],
                  wheelbase=0.33, pp_extra=mpc, offset=0.03, play=0.03)]
    out.append(R('T-2.0-shadow', 'technical', line, dict(v_max=2.0, a_lat=3.0, a_accel=2.0, a_brake=2.0), 0.26, 0.0,
                 pred['T-2.0-shadow'], wheelbase=0.33, pp_extra=mpc.replace('controller:=mpc', 'controller:=mpc_shadow')))
    return out


def runs_mpc():
    """14 Dec evening: the delay-aware MPC (mpc.py node) instead of PP, same Gym, same 0.26 s delay relay, same shim.
    Predictions from mpc.py's Gym-faithful model (exact f1tenth_gym 'st' car, + 0.04 s loop latency) before any run.
    M-C: like-for-like with F-C-formula-line-comp-wb33 (PP's best 3 m/s hall lap, 10.083 s, XTE 0.373 m).
    M-F: max-speed race-car line (formula_line.py F_max_gym: line 0.30 m from walls, friction ellipse a_lat 6,
    accel / brake 5 m/s^2, top 6.6 m/s). M-F-pp: PP on that line (its best settings) = the baseline.
    M-G: stretch (a_lat 8, top 7.5 m/s): offline DNF, run to see how far the Gym is from it."""
    MPC_C = dict(PP_C)
    FAST = dict(v_max=8.0, a_lat=6.0, a_accel=5.0, a_brake=5.0)
    f = f'{FORM}/ga_formula_line_F_max_gym.csv'
    g = f'{FORM}/ga_formula_line_G_max_gym8.csv'
    return [
        R('M-C-mpc', 'hall', f'{FORM}/ga_formula_line_C_3mps_lat1p5.csv', MPC_C, 0.26, 0.0,
          'clean, XTE ~0.07 m (PP 0.37), offline 9.90 s (PP Gym 10.08)', ctrl='mpc'),
        R('M-F-mpc', 'hall', f, FAST, 0.26, 0.0, 'clean, top 6.6 m/s, XTE ~0.21 m, offline 5.53 s',
          speed_csv=f.replace('.csv', '_speed.csv'), ctrl='mpc'),
        R('M-F-pp-comp-wb33', 'hall', f, FAST, 0.26, 0.25, 'FAIL: PP stops (XTE > 0.4 m)', wheelbase=0.33,
          speed_csv=f.replace('.csv', '_speed.csv')),
        R('M-G-mpc', 'hall', g, dict(FAST, v_max=9.0), 0.26, 0.0, 'FAIL offline (XTE 0.66 m): stretch run',
          speed_csv=g.replace('.csv', '_speed.csv'), ctrl='mpc'),
    ]


def runs_formula():
    """14 Dec: race-car (friction ellipse) GA lines from formula_line.py (1500 generations), real hall map.
    'speeds' = PP follows the line's race-car speed file (pp_sim_fast --speed-csv); 'line' = the new line with PP's
    own speed rule. Compensated runs tell PP the Gym car's wheelbase 0.33 m (suite 2 finding). D without
    compensation is left out: offline every line stops there (XTE > 0.7 m)."""
    r = []
    for sc, pp, tag, comps in (('C_3mps_lat1p5', PP_C, 'C', (0.0, 0.25)), ('D_3mps_lat3', dict(PP_C, a_lat=3.0), 'D', (0.25,))):
        line = f'{FORM}/ga_formula_line_{sc}.csv'
        spd = line.replace('.csv', '_speed.csv')
        for comp in comps:
            ct = 'comp-wb33' if comp else 'delay'
            wb = 0.33 if comp else None
            if tag == 'C':        # TUM baseline from the same export (same precision, same speed rule as the car)
                name = f'F-C-tum-{ct}'
                r.append(R(name, 'hall', f'{FORM}/tum_line_{sc}.csv', pp, 0.26, comp, FORMULA_PREDICTIONS[name],
                           wheelbase=wb))
            for kind, sp in (('speeds', spd), ('line', None)):
                name = f'F-{tag}-formula-{kind}-{ct}'
                r.append(R(name, 'hall', line, pp, 0.26, comp, FORMULA_PREDICTIONS[name], wheelbase=wb, speed_csv=sp))
    return r


# Written 14 Dec from closed_loop_formula.py (offline: kinematic car, real 0.26 s delay, wheelbase 0.26), BEFORE any
# Gym run. Offline flying laps; suite 2 found the Gym ~5 % slower than the offline model on the hall map.
# Baselines in the same model: TUM C no comp 10.10 s / XTE 0.31 m; TUM C comp 9.95 s; TUM D comp 8.17 s.
FORMULA_PREDICTIONS = {
    'F-C-tum-delay': 'clean, XTE ~0.31 m, offline 10.10 s (the baseline)',
    'F-C-tum-comp-wb33': 'clean, XTE ~0.06 m, offline 9.95 s (the baseline)',
    'F-C-formula-speeds-delay': 'clean, XTE ~0.18 m (TUM 0.31), offline 10.15 s',
    'F-C-formula-line-delay': 'clean, XTE ~0.23 m, offline 9.80 s (faster than H-C-tum-delay)',
    'F-C-formula-speeds-comp-wb33': 'clean, XTE <= 0.10 m, offline 9.83 s',
    'F-C-formula-line-comp-wb33': 'clean, XTE <= 0.10 m, offline 9.40 s',
    'F-D-formula-speeds-comp-wb33': 'clean, XTE ~0.09 m, offline 8.40 s',
    'F-D-formula-line-comp-wb33': 'clean, XTE ~0.09 m, offline 8.17 s',
}

LOCAL_DDS = True     # --network to turn off
CYCLONE_LO = ('<CycloneDDS><Domain id="any"><General><Interfaces><NetworkInterface name="lo"/></Interfaces>'
              '<AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex>'
              '<MaxAutoParticipantIndex>120</MaxAutoParticipantIndex><Peers><Peer address="localhost"/></Peers>'
              '</Discovery></Domain></CycloneDDS>')


def zsh(cmd, repo):
    """A command in a zsh with the team's ROS environment (scripts/sim_env.zsh), as one process group.
    ROS_LOCALHOST_ONLY=1: the suite's DDS traffic stays on the loopback interface. 13 Dec G4-C-ga-comp-wb33 died
    after 2 clean laps with CycloneDDS 'ddsi_udp_conn_write to udp/192.168.1.41 ... failed' (the Wi-Fi address):
    the network changed under a run that never needed it.
    16 Dec: every run aborted with 'Failed to find a free participant index for domain 42': on loopback CycloneDDS
    has no multicast and gives each process a participant index, by default at most 10 (MaxAutoParticipantIndex 9);
    the Gym launch + relay + shim + driver + logger + the ros2 daemon pass that. CYCLONE_LO raises it to 120.
    16 Dec (2nd run): ROS_LOCALHOST_ONLY=1 together with CYCLONE_LO made every node abort ('lo: the same interface
    may not be selected twice': the rmw adds lo itself). CYCLONE_LO alone pins loopback, so ROS_LOCALHOST_ONLY is
    unset here."""
    loc = f'unset ROS_LOCALHOST_ONLY; export CYCLONEDDS_URI={shlex.quote(CYCLONE_LO)} && ' if LOCAL_DDS else ''
    return ['zsh', '-c', f'cd {shlex.quote(str(repo))} && source scripts/sim_env.zsh >/dev/null && {loc}exec {cmd}']


class Proc:
    def __init__(self, name, cmd, log, dry):
        self.name, self.cmd, self.log, self.p = name, cmd, log, None
        if dry:
            print(f'  [{name}] {cmd[-1]}')
            return
        self.f = open(log, 'w')
        self.p = subprocess.Popen(cmd, stdout=self.f, stderr=subprocess.STDOUT, start_new_session=True)

    def alive(self):
        return self.p is not None and self.p.poll() is None

    def stop(self, wait=6.0):
        if not self.alive():
            return
        for sig, t in ((signal.SIGINT, wait), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
            try:
                os.killpg(self.p.pid, sig)
            except ProcessLookupError:
                return
            try:
                self.p.wait(timeout=t)
                return
            except subprocess.TimeoutExpired:
                continue


def one_run(run, repo, car_repo, out, laps, dry):
    d = out / run['name']
    d.mkdir(parents=True, exist_ok=True)
    line = repo / run['line']
    if not dry and not line.exists():
        (d / 'summary.json').write_text(json.dumps(dict(status='missing_line', line=str(line))))
        print(f'  SKIP: {line} not found')
        return
    pp = run['pp']
    fast = pp['v_max'] > 1.5 or run.get('wheelbase') is not None or run.get('speed_csv') is not None
    # planned lap from the line's own speed file is unknown here; timeout = generous per-lap budget
    lap_budget = 45.0 if pp['v_max'] <= 1.5 else 30.0
    timeout = 20.0 + lap_budget * (laps + 1)
    q = shlex.quote
    gym = (f'env TRACK={run["track"]} LINE={q(run["line"])} zsh scripts/run_sim_line.zsh open_foxglove:=false')
    shim = f'python3 tools/behavior/car_contract_shim.py --ros-args -p max_speed:={pp["v_max"]:.2f}'
    relay = f'python3 tools/ai_racing_line/gym/delay_relay.py --ros-args -p delay_s:={run["delay"]:.3f}'
    if run.get('offset') or run.get('play'):
        relay += f' -p steer_offset_rad:={run["offset"]:.3f} -p play_rad:={run["play"]:.3f}'
    logger = (f'python3 tools/ai_racing_line/gym/lap_logger.py --line {q(run["line"])} --map {MAPS[run["track"]]} '
              f'--out {q(str(d))} --laps {laps} --timeout {timeout:.0f} --stall 8')
    ppargs = (f'--ros-args -r /exploration/drive:=/pp/drive -p path_csv:={q(str(line))} -p map_frame:=car_map '
              f'-p base_frame:=ego_racecar/base_link -p speed_topic:=/ego_racecar/odom -p speed_profile:=true '
              f'-p v_max_mps:={pp["v_max"]} -p a_lat_mps2:={pp["a_lat"]} -p a_accel_mps2:={pp["a_accel"]} '
              f'-p a_brake_mps2:={pp["a_brake"]} -p steer_delay_s:={run["comp"]}'
              + (f' {run["pp_extra"]}' if run.get('pp_extra') else ''))
    if run.get('ctrl') == 'mpc':
        prof = (f'-p speed_csv:={q(str(repo / run["speed_csv"]))}' if run.get('speed_csv') else
                f'-p v_max_mps:={pp["v_max"]} -p a_lat_mps2:={pp["a_lat"]} -p a_accel_mps2:={pp["a_accel"]} '
                f'-p a_brake_mps2:={pp["a_brake"]}')
        ppc = (f'python3 tools/ai_racing_line/mpc.py node --ros-args -r /exploration/drive:=/pp/drive '
               f'-p path_csv:={q(str(line))} {prof} -p speed_cap_mps:={pp["v_max"]} -p delay_s:=0.25 '
               f'-p map_frame:=car_map -p base_frame:=ego_racecar/base_link -p odom_topic:=/ego_racecar/odom')
    elif fast:
        wb = f'--wheelbase {run["wheelbase"]} ' if run.get('wheelbase') is not None else ''
        if run.get('speed_csv'):
            wb += f'--speed-csv {q(str(repo / run["speed_csv"]))} '
        ppc = (f'python3 tools/ai_racing_line/gym/pp_sim_fast.py --car-repo {q(str(car_repo))} --ceiling {max(3.5, pp["v_max"])} '
               f'{wb}{ppargs}')
    else:
        ppc = f'python3 {q(str(car_repo / "tools/real_car_tests/pure_pursuit_driver.py"))} {ppargs}'
    print(f'\n=== {run["name"]}: {run["track"]}, {Path(run["line"]).name}, v_max {pp["v_max"]}, delay '
          f'{run["delay"]} s, PP steer_delay_s {run["comp"]} | predicted: {run["predict"]}', flush=True)
    procs = []
    try:
        procs.append(Proc('gym', zsh(gym, repo), d / 'gym.log', dry))
        if not dry:
            time.sleep(12)                              # Gym + map server up (S9 used ~10 s)
            if not procs[0].alive():
                tail = (d / 'gym.log').read_text(errors='replace').splitlines()[-6:]
                (d / 'summary.json').write_text(json.dumps(dict(status='gym_failed', run=run['name'],
                                                                predict=run['predict'], gym_log_tail=tail), indent=1))
                print('  Gym died (see gym.log), skipping this run:\n    ' + '\n    '.join(tail), flush=True)
                return
        procs.append(Proc('shim', zsh(shim, repo), d / 'shim.log', dry))
        procs.append(Proc('relay', zsh(relay, repo), d / 'relay.log', dry))
        lg = Proc('logger', zsh(logger, repo), d / 'logger.log', dry)
        procs.append(lg)
        if not dry:
            time.sleep(3)
        procs.append(Proc('pp', zsh(ppc, repo), d / 'pp.log', dry))
        if dry:
            return
        t0 = time.time()
        early = None
        while lg.alive():
            time.sleep(1.0)
            for p in procs:
                if p.name in ('gym', 'pp') and not p.alive():
                    early = f'{p.name} exited early (exit code {p.p.returncode}); see {p.log.name}'
                    print('  ' + early + '; stopping this run')
                    lg.stop()
                    break
            if time.time() - t0 > timeout + 30:
                early = 'suite timeout'
                lg.stop()
        s = json.loads((d / 'summary.json').read_text()) if (d / 'summary.json').exists() else dict(status='no_summary')
        s.update(run=run['name'], predict=run['predict'], delay_s=run['delay'], pp_steer_delay_s=run['comp'],
                 pp=pp, track=run['track'])
        if early and s.get('status') == 'stopped_by_user':
            s['status'] = 'aborted'
            s['abort_reason'] = early
        (d / 'summary.json').write_text(json.dumps(s, indent=1))
        print(f'  -> {s.get("status")}: laps {s.get("laps")}, flying {s.get("flying_lap_mean_s")} s, '
              f'XTE max {s.get("xte_max_m")} m, front clearance {s.get("clearance_front_min_m")} m, '
              f'collisions {s.get("collisions")}', flush=True)
    finally:
        for p in reversed(procs):
            if p.name != 'logger':
                p.stop()
        for p in procs:
            p.stop()
        if not dry:
            time.sleep(3)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--repo', default=str(REPO), help='the sim repo / workspace (default: this checkout)')
    ap.add_argument('--car-repo', default='~/f1tenth_uj_car', help='f1tenth_uj checkout (moatasem/real-car-tests)')
    ap.add_argument('--out', default='')
    ap.add_argument('--laps', type=int, default=7, help='laps per run incl. the standing-start lap 1')
    ap.add_argument('--only', default='', help='comma list of run names; a trailing * matches a prefix')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--network', action='store_true',
                    help='let DDS use the network (default: loopback only, immune to Wi-Fi changes; to watch from '
                         'your own terminal, paste the export line the suite prints)')
    a = ap.parse_args()
    global LOCAL_DDS
    LOCAL_DDS = not a.network
    repo = Path(a.repo).expanduser().resolve()
    car = Path(a.car_repo).expanduser()
    runs = runs_all()
    if a.only:
        keep = [s.strip() for s in a.only.split(',') if s.strip()]
        runs = [r for r in runs if any(r['name'] == k or (k.endswith('*') and r['name'].startswith(k[:-1]))
                                       for k in keep)]
    if a.list:
        for r in runs:
            print(f"{r['name']:18s} {r['track']:10s} v_max {r['pp']['v_max']}  delay {r['delay']}  "
                  f"comp {r['comp']}  {Path(r['line']).name}  -> {r['predict']}")
        return
    if not a.dry_run:
        bad = [p for p in (car / 'tools/real_car_tests/pure_pursuit_driver.py', repo / 'scripts/sim_env.zsh')
               if not p.exists()]
        if bad:
            sys.exit('missing: ' + ', '.join(map(str, bad)))
        busy = subprocess.run(zsh('ros2 node list', repo), capture_output=True, text=True, timeout=30).stdout
        if any(n in busy for n in ('/bridge', 'pure_pursuit', 'car_contract_shim')):
            sys.exit('ROS nodes from another session are running (ros2 node list):\n' + busy +
                     'Stop them first (Ctrl-C in their terminals).')
    out = Path(a.out).expanduser() if a.out else Path('~/ga_gym_results').expanduser() / \
        datetime.now().strftime('%Y%m%d_%H%M')
    out.mkdir(parents=True, exist_ok=True)
    print(f'{len(runs)} runs -> {out}  (about {2 + len(runs) * 3} min)')
    if LOCAL_DDS:
        print('to watch topics from another terminal: unset ROS_LOCALHOST_ONLY; export CYCLONEDDS_URI='
              + shlex.quote(CYCLONE_LO))
    try:
        for r in runs:
            one_run(r, repo, car, out, a.laps, a.dry_run)
    except KeyboardInterrupt:
        print('\nstopped by Ctrl-C; writing what is done')
    if not a.dry_run:
        subprocess.run([sys.executable, str(HERE / 'compare_runs.py'), str(out)])


if __name__ == '__main__':
    main()
