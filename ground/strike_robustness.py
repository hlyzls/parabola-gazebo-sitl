#!/usr/bin/env python3
"""PARABOLA Monte Carlo robustness study for the ballistic strike demo.

This is an offline design/analysis tool (pure Python standard library).  It
quantifies how the release-point accuracy degrades once the idealised facts of
the live Gazebo demo are replaced by realistic uncertainty sources:

  * constant wind (random speed/direction) and wind-estimate error
  * aerodynamic drag (Cd uncertainty / controller model mismatch)
  * target geolocation error
  * release-chain latency (uncompensated vs mean-compensated)
  * velocity-measurement noise and finite release-trigger update interval

The controller logic mirrors ground/parabola_mission.py's final phase:
    predicted_impact = aircraft_position + DropModel(measured velocity,
                                                      wind estimate, drag)
    trigger when predicted impact reaches the (estimated) target
    actual impact = target_est - d_pred + v_true * latency_residual + d_actual

Run examples:
    python3 ground/strike_robustness.py --all-presets --trials 2000 \
        --out docs/demo/robustness_summary.json
    python3 ground/strike_robustness.py --preset wind5_no_comp --trials 500
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import random
from typing import Dict, List, Tuple

G = 9.80665
RHO0 = 1.225
SCALE_HEIGHT = 8500.0
TRUE_TARGET_N = 60.0
TRUE_TARGET_E = 120.0

# Defaults match the live payload model (parabola_payload) and final approach.
DEFAULT_RELEASE_ALT = 29.35      # payload centre altitude at release (m)
DEFAULT_RADIUS = 0.05            # collision/ground-contact radius (m)
DEFAULT_SPEED = 20.0             # cruise / final ground speed (m/s)
DEFAULT_HEADING_DEG = 30.0       # latest planned final heading (deg from +x=N)
DEFAULT_MASS = 1.2               # kg
DEFAULT_AREA = 0.0064            # m^2, approx frontal area of training bomb
DEFAULT_CD = 0.35
DEFAULT_TARGET_SIGMA = 0.008     # per-axis sigma; radial mean ~1.0 cm (latest ~1.1 cm)
DEFAULT_TRIGGER_DT = 0.001       # 1 kHz release loop


def air_density(z: float) -> float:
    return RHO0 * math.exp(-max(0.0, min(z, 20000.0)) / SCALE_HEIGHT)


def simulate_drop(
    vx: float,
    vy: float,
    wind_x: float,
    wind_y: float,
    cd: float,
    area: float,
    mass: float,
    release_alt: float,
    radius: float,
    dt: float = 0.004,
) -> Tuple[float, float, float]:
    """Integrate the 3-D point-mass ballistic equation with quadratic drag.

    Returns horizontal displacement (dx, dy) and fall time t_fall.
    """
    z = release_alt
    x = 0.0
    y = 0.0
    vz = 0.0
    k = 0.5 * cd * area / max(mass, 1e-9)
    t = 0.0
    prev = None
    # Simple RK2 midpoint integration; dt=4 ms is far below the 2.44 s fall.
    while z > radius and t < 30.0:
        def accel(px_v: float, py_v: float, pz_v: float, pz: float) -> Tuple[float, float, float]:
            rx = px_v - wind_x
            ry = py_v - wind_y
            rz = pz_v
            vr = math.sqrt(rx * rx + ry * ry + rz * rz)
            rho = air_density(pz)
            c = k * rho * vr
            return (-c * rx, -c * ry, -G - c * rz)

        ax1, ay1, az1 = accel(vx, vy, vz, z)
        hx, hy, hz = vx + 0.5 * dt * ax1, vy + 0.5 * dt * ay1, vz + 0.5 * dt * az1
        mx, my, mz = x + 0.5 * dt * vx, y + 0.5 * dt * vy, z + 0.5 * dt * vz
        ax2, ay2, az2 = accel(hx, hy, hz, mz)
        nx = x + dt * hx
        ny = y + dt * hy
        nz = z + dt * hz
        nvz = vz + dt * az2
        prev = (x, y, z, vx, vy, vz, t)
        x, y, z, vz = nx, ny, nz, nvz
        t += dt
    # Linear interpolation to exact ground contact z = radius.
    if prev is not None and z <= radius and prev[2] > radius:
        x0, y0, z0, vx0, vy0, vz0, t0 = prev
        f = (z0 - radius) / max(z0 - z, 1e-12)
        x = x0 + f * (x - x0)
        y = y0 + f * (y - y0)
        t = t0 + f * dt
    return x, y, t


def gauss(rng: random.Random, mu: float, sigma: float) -> float:
    if sigma <= 0.0:
        return mu
    return rng.gauss(mu, sigma)


def percentile(sorted_vals: List[float], p: float) -> float:
    if not sorted_vals:
        return float("nan")
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    k = (len(sorted_vals) - 1) * p / 100.0
    lo = int(math.floor(k))
    hi = int(math.ceil(k))
    if lo == hi:
        return sorted_vals[lo]
    return sorted_vals[lo] + (sorted_vals[hi] - sorted_vals[lo]) * (k - lo)


def normalize_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


# Presets intentionally isolate each error source before combining them.
PRESETS: Dict[str, Dict] = {
    "ideal_current": dict(
        description="Current idealised Gazebo model: no wind/drag/latency, ~1 cm vision estimate, 1 ms trigger grid",
        wind_mode="none", cd_true=0.0, controller_drag="none",
        target_sigma=DEFAULT_TARGET_SIGMA, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
    "drag_nominal_ideal": dict(
        description="Controller and payload both use nominal quadratic drag Cd=0.35; same remaining errors as ideal_current",
        wind_mode="none", cd_true=DEFAULT_CD, controller_drag="nominal",
        target_sigma=DEFAULT_TARGET_SIGMA, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
    "drag_not_modelled_cd35": dict(
        description="Real payload has Cd=0.35 drag but controller plans with vacuum (ignores drag), like the current live mission",
        wind_mode="none", cd_true=DEFAULT_CD, controller_drag="none",
        target_sigma=DEFAULT_TARGET_SIGMA, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
    "drag_nominal_model_cd_20pct": dict(
        description="Controller includes nominal drag, true Cd varies by 20% around nominal",
        wind_mode="none", cd_true=DEFAULT_CD, cd_sigma_rel=0.20, controller_drag="nominal",
        target_sigma=DEFAULT_TARGET_SIGMA, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
    "latency_50ms_uncompensated": dict(
        description="50 ms release-chain latency (10 ms jitter), not compensated, no wind",
        wind_mode="none", cd_true=DEFAULT_CD, controller_drag="nominal",
        latency_mean=0.050, latency_sigma=0.010, compensate_latency=False,
        target_sigma=DEFAULT_TARGET_SIGMA, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
    "latency_50ms_compensated": dict(
        description="50 ms latency, mean compensated, residual 10 ms jitter, no wind",
        wind_mode="none", cd_true=DEFAULT_CD, controller_drag="nominal",
        latency_mean=0.050, latency_sigma=0.010, compensate_latency=True,
        target_sigma=DEFAULT_TARGET_SIGMA, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
    "wind5_unknown": dict(
        description="Random 5 m/s wind (sigma 1.5 m/s, random direction), controller ignores wind; drag nominal",
        wind_mode="random", wind_speed_mean=5.0, wind_speed_sigma=1.5,
        wind_est_sigma=0.0, compensate_wind=False,
        cd_true=DEFAULT_CD, controller_drag="nominal",
        target_sigma=DEFAULT_TARGET_SIGMA, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
    "wind5_estimated_1ms": dict(
        description="Random 5 m/s wind, controller uses wind estimate with 1 m/s per-component error; drag nominal",
        wind_mode="random", wind_speed_mean=5.0, wind_speed_sigma=1.5,
        wind_est_sigma=1.0, compensate_wind=True,
        cd_true=DEFAULT_CD, controller_drag="nominal",
        target_sigma=DEFAULT_TARGET_SIGMA, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
    "combined_realistic": dict(
        description="Wind 5±1.5 m/s with 1 m/s wind-estimate error, Cd ±20%, 50 ms uncompensated latency (±10 ms), target estimate sigma 10 cm, velocity noise 0.05 m/s",
        wind_mode="random", wind_speed_mean=5.0, wind_speed_sigma=1.5,
        wind_est_sigma=1.0, compensate_wind=True,
        cd_true=DEFAULT_CD, cd_sigma_rel=0.20, controller_drag="nominal",
        latency_mean=0.050, latency_sigma=0.010, compensate_latency=False,
        target_sigma=0.10, velocity_sigma=0.05, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
    "combined_latency_compensated": dict(
        description="Same as combined_realistic but mean latency compensated",
        wind_mode="random", wind_speed_mean=5.0, wind_speed_sigma=1.5,
        wind_est_sigma=1.0, compensate_wind=True,
        cd_true=DEFAULT_CD, cd_sigma_rel=0.20, controller_drag="nominal",
        latency_mean=0.050, latency_sigma=0.010, compensate_latency=True,
        target_sigma=0.10, velocity_sigma=0.05, trigger_dt=DEFAULT_TRIGGER_DT,
    ),
}


def run_preset(name: str, cfg: Dict, trials: int, seed: int, args) -> Dict:
    rng = random.Random(seed)
    speed = args.speed
    heading = math.radians(args.heading_deg)
    ux, uy = math.cos(heading), math.sin(heading)
    nx, ny = -uy, ux
    release_alt = args.release_alt
    radius = args.radius
    mass = args.mass
    area = args.area
    cd_nom = args.cd
    cd_true_mean = cfg.get("cd_true", cd_nom)
    cd_sigma_rel = cfg.get("cd_sigma_rel", 0.0)
    controller_drag = cfg.get("controller_drag", "nominal")
    wind_mode = cfg.get("wind_mode", "none")
    wind_est_sigma = cfg.get("wind_est_sigma", 0.0)
    compensate_wind = cfg.get("compensate_wind", False)
    latency_mean = cfg.get("latency_mean", 0.0)
    latency_sigma = cfg.get("latency_sigma", 0.0)
    compensate_latency = cfg.get("compensate_latency", False)
    target_sigma = cfg.get("target_sigma", 0.0)
    velocity_sigma = cfg.get("velocity_sigma", 0.0)
    trigger_dt = cfg.get("trigger_dt", 0.001)

    misses: List[float] = []
    err_n_list: List[float] = []
    err_e_list: List[float] = []
    true_fall_times: List[float] = []
    rows: List[Dict] = []

    for i in range(trials):
        # --- actual aircraft state / wind / drag ---------------------------
        spd_true = speed + gauss(rng, 0.0, velocity_sigma)
        # Measured velocity has independent noise; controller uses it.
        vmx = spd_true * ux + gauss(rng, 0.0, velocity_sigma)
        vmy = spd_true * uy + gauss(rng, 0.0, velocity_sigma)

        if wind_mode == "none":
            wx = wy = 0.0
        elif wind_mode == "fixed":
            ws = cfg.get("wind_speed", 0.0)
            wd = math.radians(cfg.get("wind_dir_deg", 0.0))
            wx, wy = ws * math.cos(wd), ws * math.sin(wd)
        else:  # random speed + uniform direction
            ws = max(0.0, gauss(rng, cfg.get("wind_speed_mean", 5.0),
                                cfg.get("wind_speed_sigma", 1.5)))
            wd = rng.uniform(0.0, 2.0 * math.pi)
            wx, wy = ws * math.cos(wd), ws * math.sin(wd)

        if compensate_wind:
            wex = wx + gauss(rng, 0.0, wind_est_sigma)
            wey = wy + gauss(rng, 0.0, wind_est_sigma)
        else:
            wex = wey = 0.0

        cd_true = max(0.0, gauss(rng, cd_true_mean, cd_true_mean * cd_sigma_rel))
        cd_pred = cd_nom if controller_drag == "nominal" else 0.0

        # --- controller's nominal ballistic displacement -------------------
        dpx, dpy, tf_pred = simulate_drop(
            vmx, vmy, wex, wey, cd_pred, area, mass, release_alt, radius
        )
        # --- true displacement at actual release velocity ------------------
        vx_true = spd_true * ux
        vy_true = spd_true * uy
        dax, day, tf_true = simulate_drop(
            vx_true, vy_true, wx, wy, cd_true, area, mass, release_alt, radius
        )

        # --- target estimate & latency -------------------------------------
        tgt_n = TRUE_TARGET_N + gauss(rng, 0.0, target_sigma)
        tgt_e = TRUE_TARGET_E + gauss(rng, 0.0, target_sigma)
        lat = max(0.0, gauss(rng, latency_mean, latency_sigma))
        if compensate_latency:
            # Mean is compensated; residual around the mean (could be +/-).
            lat_res = gauss(rng, 0.0, latency_sigma)
        else:
            lat_res = lat
        # Trigger update grid adds a uniform along-track error +/- dt/2.
        trig_grid = rng.uniform(-0.5 * trigger_dt, 0.5 * trigger_dt)
        # At trigger time the controller assumes impact at target_est:
        # release planned point = target_est - d_pred, then actual release
        # shifts by v_true * latency + along-track trigger-grid error.
        rel_n = tgt_n - dpx + vx_true * lat_res + vx_true * trig_grid
        rel_e = tgt_e - dpy + vy_true * lat_res + vy_true * trig_grid

        imp_n = rel_n + dax
        imp_e = rel_e + day
        err_n = imp_n - TRUE_TARGET_N
        err_e = imp_e - TRUE_TARGET_E
        miss = math.hypot(err_n, err_e)
        misses.append(miss)
        err_n_list.append(err_n)
        err_e_list.append(err_e)
        true_fall_times.append(tf_true)
        if args.trials_csv:
            rows.append(dict(trial=i, miss_m=miss, err_north_m=err_n,
                             err_east_m=err_e, wind_x=wx, wind_y=wy,
                             cd_true=cd_true, latency_s=lat_res,
                             t_fall_true= tf_true))

    misses_sorted = sorted(misses)
    cep50 = percentile(misses_sorted, 50)
    cep90 = percentile(misses_sorted, 90)
    cep95 = percentile(misses_sorted, 95)
    mean_miss = sum(misses) / trials
    rms = math.sqrt(sum(m * m for m in misses) / trials)
    thresholds = [0.10, 0.50, 1.0, 2.0, 3.0, 5.0]
    hit_rate = {f"{t:g}": sum(1 for m in misses if m <= t) / trials for t in thresholds}
    res = {
        "preset": name,
        "description": cfg.get("description", ""),
        "trials": trials,
        "seed": seed,
        "mean_miss_m": mean_miss,
        "rms_miss_m": rms,
        "median_miss_m": cep50,
        "cep50_m": cep50,
        "cep90_m": cep90,
        "cep95_m": cep95,
        "max_miss_m": max(misses),
        "mean_error_north_m": sum(err_n_list) / trials,
        "mean_error_east_m": sum(err_e_list) / trials,
        "std_error_north_m": math.sqrt(sum(x * x for x in err_n_list) / trials),
        "std_error_east_m": math.sqrt(sum(x * x for x in err_e_list) / trials),
        "mean_true_fall_time_s": sum(true_fall_times) / trials,
        "hit_rate": hit_rate,
        "parameters": dict(
            speed_mps=speed, heading_deg=args.heading_deg,
            release_alt_m=release_alt, mass_kg=mass, area_m2=area,
            cd_nominal=cd_nom, cd_sigma_rel=cd_sigma_rel,
            controller_drag=controller_drag, wind_mode=wind_mode,
            wind_est_sigma_mps=wind_est_sigma,
            compensate_wind=compensate_wind,
            latency_mean_s=latency_mean, latency_sigma_s=latency_sigma,
            compensate_latency=compensate_latency,
            target_sigma_m=target_sigma, velocity_sigma_mps=velocity_sigma,
            trigger_dt_s=trigger_dt,
        ),
    }
    if args.trials_csv:
        res["_rows"] = rows
    return res


def print_summary(r: Dict) -> None:
    print(f"\n=== {r['preset']} ({r['trials']} trials) ===")
    print(r["description"])
    print(f"  mean={r['mean_miss_m']*100:.2f} cm  median/CEP50={r['cep50_m']*100:.2f} cm  "
          f"CEP90={r['cep90_m']*100:.2f} cm  CEP95={r['cep95_m']*100:.2f} cm  "
          f"max={r['max_miss_m']*100:.2f} cm")
    print("  hit rate: " + "  ".join(
        f"<{k}m={v*100:.1f}%" for k, v in r["hit_rate"].items())
    )


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--trials", type=int, default=1000)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--preset", choices=sorted(PRESETS) + ["all"], default="all")
    ap.add_argument("--all-presets", action="store_true")
    ap.add_argument("--speed", type=float, default=DEFAULT_SPEED)
    ap.add_argument("--heading-deg", type=float, default=DEFAULT_HEADING_DEG)
    ap.add_argument("--release-alt", type=float, default=DEFAULT_RELEASE_ALT)
    ap.add_argument("--radius", type=float, default=DEFAULT_RADIUS)
    ap.add_argument("--mass", type=float, default=DEFAULT_MASS)
    ap.add_argument("--area", type=float, default=DEFAULT_AREA)
    ap.add_argument("--cd", type=float, default=DEFAULT_CD)
    ap.add_argument("--out", default="")
    ap.add_argument("--trials-csv", default="",
                    help="optional CSV file for per-trial errors (single preset)")
    args = ap.parse_args()

    names = list(PRESETS) if (args.all_presets or args.preset == "all") else [args.preset]
    results = []
    for k, name in enumerate(names):
        # Different reproducible seed stream per preset while sharing base seed.
        r = run_preset(name, PRESETS[name], args.trials, args.seed + k * 1009, args)
        print_summary(r)
        if args.trials_csv and len(names) == 1 and "_rows" in r:
            os.makedirs(os.path.dirname(os.path.abspath(args.trials_csv)), exist_ok=True)
            with open(args.trials_csv, "w", newline="", encoding="utf-8") as fh:
                w = csv.DictWriter(fh, fieldnames=list(r["_rows"][0].keys()))
                w.writeheader()
                w.writerows(r["_rows"])
        r.pop("_rows", None)
        results.append(r)

    if args.out:
        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        with open(args.out, "w", encoding="utf-8") as fh:
            json.dump(results, fh, ensure_ascii=False, indent=2)
        print(f"\nWrote {args.out}")


if __name__ == "__main__":
    main()
