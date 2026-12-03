"""Scenario runner and metrics for the offline controller twin.

    python run.py                      baseline ("integral") on every scenario
    python run.py --variant pi         run the PI candidate
    python run.py --sweep              grid-search kp / ki for the PI candidate
    python run.py --csv <path>         dump the trace of the last scenario
"""

import argparse
import math
import os
import random
import sys

from controller_model import CT_FAULT, Config, Controller
from plant import Plant, PlantParams

TICK_MS = 1
SAMPLE_MS = 5
TARGET_REFRESH_MS = 50


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


# -- sensor synthesis --------------------------------------------------------
def encode_angle(deg, cfg):
    shaft = deg / cfg.angle_sign + cfg.angle_zero_deg
    return int(round(shaft * 32768.0 / 360.0)) & 0x7FFF


def encode_torque(nm, cfg):
    if cfg.torque_nm_per_count == 0:
        return int(round(cfg.torque_zero))
    return int(round(cfg.torque_zero + nm / cfg.torque_nm_per_count))


# -- scenarios ---------------------------------------------------------------
def push(t, level, t0=0.85, ramp=0.4):
    """Player applies `level` N.m, easing in from zero after t0.

    The device engages at t = 1.0 s; ramping the player keeps the handle from
    free-running before the brake has any torque.
    """
    return level * clamp((t - t0) / ramp, 0.0, 1.0)


def player_hold_10(t):
    return push(t, 10.0)


def player_release(t):
    return push(t, 10.0) if t < 2.0 else 6.0


def player_ramp_up(t):
    return 2.0 + 10.0 * clamp((t - 0.5) / 2.0, 0.0, 1.0)


def player_hold_7(t):
    return push(t, 7.0)


def player_regrip(t):
    """Pushes hard, eases off briefly, then pushes again: exposes wind-up.

    The easing window stays below stall_ms so the lock does not interfere.
    """
    if t < 2.0:
        return push(t, 10.0)
    if t < 2.6:
        return 6.0
    return 10.0


def target_step(t):
    return 4.0 if t < 2.5 else 8.0


# The brake can only regulate the torque the player actually applies: while the
# player stays below the set torque the shaft is static and the load cell reads
# the player, not the setpoint. Tracking is therefore exercised in the slipping
# regime, where the player pushes harder than the set torque.
SCENARIOS = [
    dict(name="track", title="player 10 N.m, target 8 N.m (slip regulation)",
         duration=6.0, target=8.0, start=1.0, player=player_hold_10, kind="track"),
    dict(name="step", title="target 4 -> 8 N.m, player 10 N.m",
         duration=7.0, target=target_step, start=1.0, player=player_hold_10, kind="track"),
    dict(name="release", title="player drops 10 -> 6 N.m under an 8 N.m target",
         duration=6.0, target=8.0, start=1.0, player=player_release, kind="lock"),
    dict(name="dowin", title="player ramps 2 -> 12 N.m (wins)",
         duration=6.0, target=8.0, start=1.0, player=player_ramp_up, kind="track"),
    dict(name="stall", title="unreachable: player 7 N.m against 9 N.m target",
         duration=6.0, target=9.0, start=1.0, player=player_hold_7, kind="lock"),
    dict(name="regrip", title="10 -> 6 -> 10 N.m: wind-up recovery",
         duration=6.0, target=8.0, start=1.0, player=player_regrip, kind="track"),
]


class Row:
    __slots__ = ("t", "player", "torque", "brake", "duty", "current", "angle",
                 "speed", "requested", "effective", "state", "mode", "faults")


def run_scenario(sc, cfg, plant_params=None, duration=None, target=None,
                 start=None, player=None):
    """Run one scenario; returns (rows, metrics)."""
    cfg = cfg or Config()
    plant = Plant(plant_params or PlantParams())
    ctrl = Controller(cfg)

    holder = {"duty": 0.0, "failed": False}

    def sink(duty):
        if not math.isfinite(duty) or duty < 0 or duty > 1:
            holder["failed"] = True
            return False
        holder["duty"] = duty
        return True

    duration = duration if duration is not None else sc["duration"]
    target = target if target is not None else sc["target"]
    start = start if start is not None else sc["start"]
    player_fn = player if player is not None else sc["player"]
    target_fn = target if callable(target) else (lambda _t: target)
    nominal = target_fn(duration)

    rows = []
    started = False
    rng = random.Random(20261121)
    duration_ms = int(duration * 1000)
    start_ms = int(start * 1000)

    for now in range(0, duration_ms + 1, TICK_MS):
        t = now / 1000.0
        player = player_fn(t)
        plant.step(holder["duty"], player, TICK_MS / 1000.0)

        if now % TARGET_REFRESH_MS == 0:
            ctrl.set_target(now, target_fn(now / 1000.0))
        if not started and now >= start_ms:
            started = ctrl.start(now)

        if now % SAMPLE_MS == 0:
            # Same order as ClosedLoop_Poll: step, sample, step.
            ctrl.step(now, sink)
            raw = encode_torque(plant.torque_nm, cfg) + rng.randint(-1, 1)
            word = encode_angle(plant.angle_deg, cfg)
            ctrl.sample(now, raw, word, not holder["failed"])
            ctrl.step(now, sink)

            r = Row()
            r.t = t
            r.player = player
            r.torque = plant.torque_nm
            r.brake = plant.brake_nm
            r.duty = ctrl.duty
            r.current = ctrl.current_a
            r.angle = plant.angle_deg
            r.speed = plant.speed_dps
            r.requested = ctrl.requested_nm
            r.effective = ctrl.effective_nm
            r.state = ctrl.state
            r.mode = ctrl.mode
            r.faults = ctrl.faults
            rows.append(r)

        if ctrl.state == CT_FAULT:
            break

    return rows, metrics(rows, start, nominal)


def metrics(rows, start_t, target):
    m = {}
    if not rows:
        return m
    first = 0
    while first < len(rows) and rows[first].t < start_t:
        first += 1
    first = min(first, len(rows) - 1)
    tail_start = first + int((len(rows) - first) * 0.6)

    peak = 0.0
    max_current = 0.0
    sum_duty = 0.0
    iae = 0.0
    tail_torque = 0.0
    tail_error = 0.0
    max_tail_error = 0.0
    tail_n = 0
    chatter = 0
    prev_slope = 0.0
    prev_duty = rows[first].duty
    step_sq = 0.0
    step_n = 0
    # A duty step below ~0.5 % (about 0.06 N.m) is below what the brake can
    # resolve; only larger reversals are counted as real chatter.
    CHATTER_STEP = 0.005

    for i in range(first, len(rows)):
        r = rows[i]
        peak = max(peak, abs(r.torque))
        max_current = max(max_current, r.current)
        sum_duty += r.duty
        if i > first:
            iae += abs(rows[i - 1].effective - abs(rows[i - 1].torque)) * SAMPLE_MS / 1000.0
        if i >= tail_start:
            tail_torque += abs(r.torque)
            tail_error += abs(r.effective - abs(r.torque))
            max_tail_error = max(max_tail_error, abs(r.effective - abs(r.torque)))
            tail_n += 1
        slope = r.duty - prev_duty
        step_sq += slope * slope
        step_n += 1
        if prev_slope * slope < 0 and abs(slope) > CHATTER_STEP:
            chatter += 1
        if abs(slope) > 1e-6:
            prev_slope = slope
        prev_duty = r.duty

    n = len(rows) - first
    m["steady_torque"] = tail_torque / tail_n if tail_n else 0.0
    m["steady_error"] = tail_error / tail_n if tail_n else 0.0
    m["max_tail_error"] = max_tail_error
    m["peak_torque"] = peak
    m["overshoot_pct"] = max(0.0, 100.0 * (peak - target) / target) if target > 0 else 0.0
    m["iae"] = iae
    m["mean_duty"] = sum_duty / n if n else 0.0
    m["max_current"] = max_current
    m["chatter"] = chatter

    band = 0.05 * target
    settle = -1.0
    for r in rows[first:]:
        if abs(r.effective - abs(r.torque)) > band:
            settle = r.t
    m["settle_s"] = settle - start_t if settle >= 0 else 0.0

    last = rows[-1]
    m["final_state"] = last.state
    m["final_mode"] = last.mode
    m["final_faults"] = last.faults
    m["tripped"] = last.state == CT_FAULT
    m["rows"] = len(rows)
    return m


def print_metrics(name, title, m, target):
    flag = "  TRIPPED" if m["tripped"] else ""
    print(f"  {name:<8} {title}")
    print(f"           steady {m['steady_torque']:.2f}/{target:.2f} N.m | "
          f"tail err {m['steady_error']:.3f} (max {m['max_tail_error']:.3f}) | "
          f"peak {m['peak_torque']:.2f} | over {m['overshoot_pct']:.1f}%")
    print(f"           settle {m['settle_s']:.2f}s | IAE {m['iae']:.3f} | "
          f"duty {m['mean_duty']:.3f} | Imax {m['max_current']:.3f} | "
          f"reversals {m['chatter']} | mode {m['final_mode']} faults {m['final_faults']}{flag}")


def write_csv(path, rows):
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("t_s,player_nm,torque_nm,brake_nm,duty,current_a,angle_deg,speed_dps,"
                "requested_nm,effective_nm,state,mode,faults\n")
        for r in rows:
            f.write(f"{r.t:.3f},{r.player:.3f},{r.torque:.3f},{r.brake:.3f},"
                    f"{r.duty:.4f},{r.current:.4f},{r.angle:.3f},{r.speed:.2f},"
                    f"{r.requested:.3f},{r.effective:.3f},{r.state},{r.mode},{r.faults}\n")


def score(metrics_by_name, kinds=None):
    """Lower is better.

    Tracking scenarios compete on tracking error, overshoot and chatter.
    Lock scenarios only check that the controller ends up locked without a trip:
    their setpoint is unreachable by construction, so their IAE is not a tuning
    signal.
    """
    kinds = kinds or {}
    total = 0.0
    for name, m in metrics_by_name.items():
        if m["tripped"]:
            total += 100.0
            continue
        if kinds.get(name) == "lock":
            total += 0.0 if m["final_mode"] == 3 else 2.0
            continue
        total += m["iae"]
        total += 0.5 * m["max_tail_error"]
        total += 0.02 * m["overshoot_pct"]
        total += 0.001 * m["chatter"]
    return total


def sweep(scenarios):
    print("sweep: kp [A/N.m] x ki [A/(N.m.s)] for the PI candidate\n")
    print(f"{'kp':>6} {'ki':>6} {'score':>9} {'IAE':>7} {'tail':>6} {'over':>6} {'trip':>5}")
    best = None
    for kp in (0.0, 0.02, 0.05, 0.1, 0.2):
        for ki in (0.05, 0.1, 0.15, 0.3, 0.5):
            cfg = Config(feedback_variant="pi", kp_a_per_nm=kp, feedback_a_per_nm_s=ki)
            results = {}
            kinds = {}
            for sc in scenarios:
                _, m = run_scenario(sc, cfg)
                results[sc["name"]] = m
                kinds[sc["name"]] = sc["kind"]
            s = score(results, kinds)
            iae = sum(m["iae"] for n, m in results.items() if kinds[n] == "track")
            tail = max((m["max_tail_error"] for n, m in results.items() if kinds[n] == "track"),
                       default=0.0)
            over = sum(m["overshoot_pct"] for n, m in results.items() if kinds[n] == "track")
            trips = sum(1 for m in results.values() if m["tripped"])
            print(f"{kp:6.2f} {ki:6.2f} {s:9.3f} {iae:7.3f} {tail:6.2f} {over:6.1f} {trips:5d}")
            if best is None or s < best[0]:
                best = (s, kp, ki)
    print(f"\nbest: kp={best[1]:.2f} A/N.m, ki={best[2]:.2f} A/(N.m.s), score {best[0]:.3f}")
    return best


def nominal_target(sc):
    target = sc["target"]
    return target(sc["duration"]) if callable(target) else target


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variant", choices=("integral", "pi", "trim"), default="pi")
    parser.add_argument("--kp", type=float, default=0.05)
    parser.add_argument("--ki", type=float, default=0.15)
    parser.add_argument("--sweep", action="store_true")
    parser.add_argument("--csv", default=None)
    parser.add_argument("--trace", action="store_true",
                        help="print a 250 ms trace of every scenario")
    parser.add_argument("--only", default=None, help="run one scenario by name")
    parser.add_argument("--curve", type=float, default=None,
                        help="override plant curve_scale (1.0 = feedforward exact)")
    args = parser.parse_args(argv)

    if args.sweep:
        sweep(SCENARIOS)
        return 0

    gains = (
        dict(motion_kp_a_per_nm=args.kp, motion_ki_a_per_nm_s=args.ki)
        if args.variant == "trim"
        else dict(kp_a_per_nm=args.kp, feedback_a_per_nm_s=args.ki)
    )
    cfg = Config(feedback_variant=args.variant, **gains)
    plant_params = PlantParams(curve_scale=args.curve) if args.curve is not None else None
    print(f"variant={args.variant} kp={args.kp} ki={args.ki}"
          + (f" curve_scale={args.curve}" if args.curve is not None else "") + "\n")
    total = 0.0
    last_rows = None
    for sc in SCENARIOS:
        if args.only and sc["name"] != args.only:
            continue
        rows, m = run_scenario(sc, cfg, plant_params=plant_params)
        print_metrics(sc["name"], sc["title"], m, nominal_target(sc))
        if args.trace:
            print("           t     player  torque  speed   duty   exc  eff  mode lock")
            for r in rows[::50]:
                print(f"           {r.t:4.2f}  {r.player:6.2f}  {r.torque:6.2f}  "
                      f"{r.speed:6.1f}  {r.duty:5.3f}  {r.brake:5.2f}  "
                      f"{r.effective:4.1f}  {r.mode:4d}")
        total += score({sc["name"]: m}, {sc["name"]: sc["kind"]})
        last_rows = rows
        print()
    print(f"aggregate score {total:.3f}  (lower is better)")

    if args.csv and last_rows:
        write_csv(args.csv, last_rows)
        print(f"trace written to {args.csv}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
