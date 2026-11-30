"""Would this motor do in that joint of Dropbear? Replays the torque and speed each joint asked for in 17 recorded
motions against a motor's torque-speed envelope, and adds whether it fits the CAD.

    python select_motor.py                              the final build: every joint, its motor, how it copes
    python select_motor.py --joint knee --motor X10-200 one motor in one joint, motion by motion
    python select_motor.py --joint knee                 every catalogue motor in the knee, best first
    python select_motor.py --list                       joints and motors
    python select_motor.py --json ...                   the same, as JSON

Envelope (as the simulator models it): the peak torque, and above it a straight line through the rated point that
falls to zero at the no-load speed. Demand = the PD torque the policy asked for (before the motor clipped it) and the
joint speed, both sides of the robot, every 20 ms. Heat = RMS torque over a motion against the rated torque.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
RPM = 2 * math.pi / 60

# joint slot -> (left motor name, right motor name) in the recordings; the final build's choice
JOINTS = {
    "hip roll": (("PG_left_leg_pitch", "PG_right_leg_pitch"), "X8-120"),
    "hip yaw": (("PG_left_leg_roll", "PG_right_leg_roll"), "X8-120"),
    "hip pitch": (("LL_hip_joint", "RL_hip_joint"), "X8-120"),
    "knee": (("LL_knee_actuator_joint", "RL_knee_actuator_joint"), "X10-200"),
    "ankle A": (("LL_Revolute67", "RL_Revolute67"), "X6-60"),
    "ankle B": (("LL_Revolute81", "RL_Revolute81"), "X6-60"),
    "shoulder pitch": (("LH_yaw", "RH_yaw"), "X10-200"),
    "shoulder roll": (("LH_pitch", "RH_pitch"), "X8-120"),
    "upper-arm twist": (("LH_roll", "RH_roll"), "X8 Pro"),
    "elbow": (("LH_elbow_joint", "RH_elbow_joint"), "X8-120"),
    "wrist roll": (("LH_wrist_roll", "RH_wrist_roll"), "X8 Pro"),
}
ALIASES = {"x8 pro": "x8-pro", "x10 1:7": "x10-40"}


def motors() -> dict[str, dict]:
    cat = json.loads((ROOT / "data/catalog.json").read_text(encoding="utf-8"))["actuators"]
    extra = json.loads((ROOT / "data/extra_motors.json").read_text(encoding="utf-8"))["actuators"]
    return {a["id"]: a for a in cat + extra}


def find(models: dict, name: str) -> dict:
    key = ALIASES.get(name.lower(), name.lower())
    hits = [a for i, a in models.items() if i == key or i.endswith("-" + key) or a["model"].lower() == key]
    if not hits:
        raise SystemExit(f"no motor '{name}'; try --list")
    return hits[0]


def envelope(m: dict, w: np.ndarray) -> np.ndarray:
    """Torque available [N m] at joint speed w [rad/s]."""
    rated, peak, wr, w0 = m["ratedNm"], m["peakNm"], m["ratedRpm"] * RPM, m["noLoadRpm"] * RPM
    line = rated * (w0 - w) / max(w0 - wr, 1e-6)
    return np.clip(np.minimum(peak, line), 0.0, None)


def demand() -> dict[str, dict]:
    out = {}
    for f in sorted((ROOT / "data/demand").glob("*.npz")):
        z = np.load(f)
        names = [str(x) for x in z["motor_names"]]
        out[f.stem] = {n: (np.abs(z["tau_pd"][:, i]), np.abs(z["tau"][:, i]), np.abs(z["qd"][:, i]))
                       for i, n in enumerate(names)}
    return out


def score(m: dict, joint: str, dem: dict, fit: dict | None) -> dict:
    sides, _ = JOINTS[joint]
    per, over_all, n_all = [], 0, 0
    for mo, d in dem.items():
        for side in sides:
            asked, got, w = d[side]
            env = envelope(m, w)
            short = asked - env
            rms = float(np.sqrt(np.mean(got ** 2)))
            per.append({"motion": mo, "side": "L" if side.startswith(("L", "PG_left")) else "R",
                        "peak_Nm": float(asked.max()), "speed_max_rpm": float(w.max() / RPM),
                        "frames_over": int((short > 0).sum()), "worst_short_Nm": float(max(short.max(), 0.0)),
                        "rms_over_rated": rms / m["ratedNm"]})
            over_all += int((short > 0).sum())
            n_all += len(asked)
    worst = max(per, key=lambda r: r["rms_over_rated"])
    frac = over_all / max(n_all, 1)
    heat = worst["rms_over_rated"]
    fit_v = None
    if fit:
        slot = fit["slots"].get(sides[0], {})
        fv = slot.get("motors", {}).get(m["id"])
        fit_v = fv["verdict"] if fv else ("on the robot" if m["id"] == "myactuator-x8-pro" else None)
    verdict = "ok" if frac == 0 and heat <= 0.8 else "tight" if frac < 0.005 and heat <= 1.0 else "over"
    return {"joint": joint, "motor": m["model"], "id": m["id"], "mass_kg": m["massKg"],
            "peak_Nm": max(r["peak_Nm"] for r in per), "peak_motor_Nm": m["peakNm"],
            "speed_max_rpm": max(r["speed_max_rpm"] for r in per), "no_load_rpm": m["noLoadRpm"],
            "frames_over_pct": 100 * frac, "worst_short_Nm": max(r["worst_short_Nm"] for r in per),
            "heat_worst": heat, "heat_worst_motion": f"{worst['motion']} ({worst['side']})",
            "fits_cad": fit_v, "verdict": verdict, "per_motion": per}


def table(rows: list[dict]) -> str:
    h = (f"{'joint':16s} {'motor':10s} {'kg':>5s} {'asked peak':>10s} {'motor peak':>10s} {'max rpm':>8s} "
         f"{'no-load':>8s} {'over env':>9s} {'heat':>6s}  {'hardest motion':24s} {'CAD fit':10s} verdict")
    lines = [h, "-" * len(h)]
    for r in rows:
        lines.append(f"{r['joint']:16s} {r['motor']:10s} {r['mass_kg']:5.2f} {r['peak_Nm']:8.1f} Nm {r['peak_motor_Nm']:7.0f} Nm "
                     f"{r['speed_max_rpm']:8.0f} {r['no_load_rpm']:8.0f} {r['frames_over_pct']:8.2f}% "
                     f"{r['heat_worst']:5.2f}x  {r['heat_worst_motion']:24s} {str(r['fits_cad'] or '-'):10s} {r['verdict']}")
    return "\n".join(lines)


def main() -> int:
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--joint", help="e.g. knee, 'hip pitch', 'ankle A'")
    ap.add_argument("--motor", help="e.g. X10-200, X8-120, cubemars-ak10-9, 'X8 Pro'")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--json", action="store_true")
    a = ap.parse_args()
    models = motors()
    if a.list:
        print("joints:", ", ".join(JOINTS))
        for m in models.values():
            print(f"  {m['id']:22s} {m['ratedNm']:6.1f} / {m['peakNm']:5.0f} N m  {m['noLoadRpm']:6.0f} rpm  {m['massKg']:.2f} kg")
        return 0
    dem = demand()
    fit_p = ROOT / "data/fit_catalog.json"
    fit = json.loads(fit_p.read_text(encoding="utf-8")) if fit_p.is_file() else None
    jmatch = {j.lower(): j for j in JOINTS}
    if a.joint and a.joint.lower() not in jmatch:
        raise SystemExit(f"no joint '{a.joint}'; joints: {', '.join(JOINTS)}")
    joint = jmatch.get((a.joint or "").lower())
    if joint and a.motor:
        r = score(find(models, a.motor), joint, dem, fit)
        if a.json:
            print(json.dumps(r, indent=1))
            return 0
        print(table([r]))
        print(f"\n{'motion':16s} side  asked peak  max rpm  frames over  worst short  heat")
        for p in sorted(r["per_motion"], key=lambda p: -p["rms_over_rated"]):
            print(f"{p['motion']:16s} {p['side']:4s} {p['peak_Nm']:8.1f} Nm {p['speed_max_rpm']:7.0f} {p['frames_over']:11d} "
                  f"{p['worst_short_Nm']:9.1f} Nm {p['rms_over_rated']:5.2f}x")
        return 0
    if joint:
        rows = [score(m, joint, dem, fit) for m in models.values()]
        rank = {"ok": 0, "tight": 1, "over": 2}
        fit_rank = {"fits": 0, "designed": 0, "on the robot": 0, "brackets": 1, None: 2, "blocked": 3}
        # usable first (copes with the demand and is not blocked in the CAD), then by margin, fit and mass
        rows.sort(key=lambda r: (r["verdict"] == "over" or r["fits_cad"] == "blocked", rank[r["verdict"]],
                                 fit_rank.get(r["fits_cad"], 2), r["mass_kg"]))
    else:
        rows = [score(find(models, mo), j, dem, fit) for j, (_, mo) in JOINTS.items()]
    if a.json:
        print(json.dumps([{k: v for k, v in r.items() if k != "per_motion"} for r in rows], indent=1))
        return 0
    print(table(rows))
    print("\nover env = share of frames where the asked torque is past the motor's envelope at that speed; "
          "heat = RMS torque / rated in the hardest motion (over 1.0x heats up within minutes).\n"
          "CAD fit (dropbear_cad tools/fit_catalog.py): designed = the brackets were re-made for it; fits = fits as is; "
          "brackets = needs bracket changes; blocked = runs into hard parts.\n"
          "Demand: 17 motions tracked by lib_v4_safe on the final build with 1 kg hands (simulation). That tracker "
          "crouches and loads the ankles; the default walker keeps them at 0.37-0.51x rated (README).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
