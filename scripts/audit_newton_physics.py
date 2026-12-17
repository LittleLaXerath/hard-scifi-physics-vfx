"""Programmatic hard-gate physics, ballistics, and geometry auditor for hard sci-fi VFX.

Runs standalone on telemetry JSON (Python 3 stdlib only) or inside Blender 5.3+
on a .blend scene with world-space BVHTree collision, ray_cast, symmetry,
and fluid-domain Zero-G verification. Any FAIL exits with non-zero status (1).
"""
from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

_SCRIPT_DIR = str(Path(__file__).resolve().parent)
if _SCRIPT_DIR not in sys.path:
    sys.path.insert(0, _SCRIPT_DIR)

import thruster_solver as ts  # noqa: E402

G_STD = 9.80665
DEFAULT_BLENDER_EXE = Path(r"D:\Blender Workbench\Blender\blender.exe")

DEFAULT_THRESHOLDS: Dict[str, Any] = {
    "fighter_max_g": 9.0,
    "fighter_liquid_max_g": 12.5,
    "capital_ship_max_g": 2.0,
    "ordnance_max_g": 40.0,
    "jerk_spike_gps": 120.0,
    "throttle_causal_min": 0.5,
    "retrograde_accel_mps2": -0.5,
    "retrograde_strong_mps2": -2.0,
    "retrograde_min_run": 3,
    "retrograde_strong_min_run": 2,
    "muzzle_offset_max_m": 0.15,
    "cone_angle_max_deg": 20.0,
    "autocannon_cone_max_deg": 10.0,
    "vel_cone_max_deg": 25.0,
    "crab_angle_max_deg": 1.5,
    "impact_surface_max_m": 0.5,
    "min_clearance_m": 0.5,
    "in_medias_res_min_projectiles": 6,
    "symmetry_max_gap_m": 0.25,
    "thruster_residual_max_rel": 0.02,
    "roll_accel_sync_min_rad_s2": 0.15,
    "rcs_active_min_u": 0.005,
    "rcs_idle_max_u": 0.005,
    "attitude_idle_alpha_max_rad_s2": 0.03,
    "attitude_idle_omega_max_rad_s": 0.03,
    "ventral_parasitic_arm_max_m": 0.05,
    "evasion_bank_trigger_deg": 8.0,
    "evasion_roll_rate_trigger_deg_s": 8.0,
    "evasion_lat_g_trigger": 0.5,
    "evasion_steady_bank_max_deg": 4.5,
    "evasion_steady_roll_rate_max_deg_s": 4.0,
    "evasion_steady_lat_g_max": 0.25,
    "evasion_threat_max_miss_m": 20.0,
    "evasion_min_threats_per_window": 1,
    "evasion_window_lookback_s": 0.65,
    "evasion_window_lookahead_s": 0.85,
    "muzzle_back_tol_m": 0.05,
}

AXIS_VECTORS: Dict[str, Tuple[float, float, float]] = {
    "+X": (1.0, 0.0, 0.0),
    "-X": (-1.0, 0.0, 0.0),
    "+Y": (0.0, 1.0, 0.0),
    "-Y": (0.0, -1.0, 0.0),
    "+Z": (0.0, 0.0, 1.0),
    "-Z": (0.0, 0.0, -1.0),
}


def v_add(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def v_sub(a: Sequence[float], b: Sequence[float]) -> Tuple[float, float, float]:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def v_scale(a: Sequence[float], s: float) -> Tuple[float, float, float]:
    return (a[0] * s, a[1] * s, a[2] * s)


def v_dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def v_norm(a: Sequence[float]) -> float:
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def v_unit(a: Sequence[float]) -> Optional[Tuple[float, float, float]]:
    n = v_norm(a)
    if n < 1e-9:
        return None
    return (a[0] / n, a[1] / n, a[2] / n)


def angle_deg(a: Sequence[float], b: Sequence[float]) -> Optional[float]:
    ua = v_unit(a)
    ub = v_unit(b)
    if ua is None or ub is None:
        return None
    c = max(-1.0, min(1.0, v_dot(ua, ub)))
    return math.degrees(math.acos(c))


def quat_rotate_vec(q_wxyz: Sequence[float], v: Sequence[float]) -> Tuple[float, float, float]:
    """Rotate 3D vector v by unit quaternion (w, x, y, z)."""
    w, x, y, z = q_wxyz
    qn = math.sqrt(w * w + x * x + y * y + z * z)
    if qn < 1e-9:
        return (v[0], v[1], v[2])
    w, x, y, z = w / qn, x / qn, y / qn, z / qn
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def resolve_forward(sample: Dict[str, Any], forward_axis: str = "+Y") -> Optional[Tuple[float, float, float]]:
    if "forward" in sample and sample["forward"] is not None:
        return v_unit(sample["forward"])
    if "quat_wxyz" in sample and sample["quat_wxyz"] is not None:
        base = AXIS_VECTORS.get(forward_axis.upper(), (0.0, 1.0, 0.0))
        return v_unit(quat_rotate_vec(sample["quat_wxyz"], base))
    return None


def compute_kinematics(frames: List[Dict[str, Any]], fps: float) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float]]]:
    """Compute per-frame velocity and acceleration via second-order finite differences."""
    n = len(frames)
    times = [float(f["frame"]) / fps for f in frames]
    positions = [tuple(float(c) for c in f["pos"]) for f in frames]

    velocities: List[Tuple[float, float, float]] = []
    for i in range(n):
        if "vel" in frames[i] and frames[i]["vel"] is not None:
            velocities.append(tuple(float(c) for c in frames[i]["vel"]))
        elif n == 1:
            velocities.append((0.0, 0.0, 0.0))
        elif i == 0:
            dt = times[1] - times[0]
            velocities.append(v_scale(v_sub(positions[1], positions[0]), 1.0 / dt))
        elif i == n - 1:
            dt = times[n - 1] - times[n - 2]
            velocities.append(v_scale(v_sub(positions[n - 1], positions[n - 2]), 1.0 / dt))
        else:
            dt = times[i + 1] - times[i - 1]
            velocities.append(v_scale(v_sub(positions[i + 1], positions[i - 1]), 1.0 / dt))

    accels: List[Tuple[float, float, float]] = []
    for i in range(n):
        if "acc" in frames[i] and frames[i]["acc"] is not None:
            accels.append(tuple(float(c) for c in frames[i]["acc"]))
        elif n < 3:
            accels.append((0.0, 0.0, 0.0))
        else:
            idx = max(1, min(n - 2, i))
            dt0 = times[idx] - times[idx - 1]
            dt1 = times[idx + 1] - times[idx]
            v_prev = v_scale(v_sub(positions[idx], positions[idx - 1]), 1.0 / dt0)
            v_next = v_scale(v_sub(positions[idx + 1], positions[idx]), 1.0 / dt1)
            accels.append(v_scale(v_sub(v_next, v_prev), 2.0 / (dt0 + dt1)))

    return velocities, accels


def add_violation(
    violations: List[Dict[str, Any]],
    code: str,
    subject: str,
    message: str,
    frame: Optional[int] = None,
    details: Optional[Dict[str, Any]] = None,
) -> None:
    entry: Dict[str, Any] = {
        "severity": "FAIL",
        "code": code,
        "subject": subject,
        "message": message,
    }
    if frame is not None:
        entry["frame"] = int(frame)
    if details:
        entry["details"] = details
    violations.append(entry)


def _craft_g_limit(craft: Dict[str, Any], thr: Dict[str, Any]) -> float:
    if craft.get("max_g") is not None:
        return float(craft["max_g"])
    cls = str(craft.get("class", "fighter")).lower()
    mapping = {
        "fighter": float(thr["fighter_max_g"]),
        "fighter_liquid_g": float(thr["fighter_liquid_max_g"]),
        "capital_ship": float(thr["capital_ship_max_g"]),
        "ordnance": float(thr["ordnance_max_g"]),
    }
    return mapping.get(cls, float(thr["fighter_max_g"]))


def audit_crafts(
    crafts: List[Dict[str, Any]],
    fps: float,
    default_fwd_axis: str,
    thr: Dict[str, Any],
    violations: List[Dict[str, Any]],
) -> Tuple[Dict[str, Any], Dict[str, Dict[int, Dict[str, Any]]]]:
    craft_summaries: Dict[str, Any] = {}
    craft_lookup: Dict[str, Dict[int, Dict[str, Any]]] = {}

    for craft in crafts:
        name = str(craft.get("name", "unnamed_craft"))
        frames = craft.get("frames", [])
        fwd_axis = str(craft.get("forward_axis", default_fwd_axis))
        if len(frames) < 3:
            add_violation(
                violations,
                "INVALID_FRAME_ORDER",
                name,
                f"Craft '{name}' needs at least 3 trajectory samples, got {len(frames)}.",
            )
            continue

        frame_nums = [int(f["frame"]) for f in frames]
        if any(frame_nums[i] >= frame_nums[i + 1] for i in range(len(frame_nums) - 1)):
            add_violation(
                violations,
                "INVALID_FRAME_ORDER",
                name,
                f"Craft '{name}' frames must be strictly increasing.",
            )
            continue

        velocities, accels = compute_kinematics(frames, fps)
        g_limit = _craft_g_limit(craft, thr)
        jerk_limit = float(craft.get("max_jerk_gps", thr["jerk_spike_gps"]))

        max_g = 0.0
        max_g_frame = frame_nums[0]
        max_jerk = 0.0
        max_jerk_frame = frame_nums[0]
        retro_run: List[Tuple[int, float, float]] = []
        strong_retro_run: List[Tuple[int, float, float]] = []
        retro_violations_recorded = 0
        lookup: Dict[int, Dict[str, Any]] = {}

        def flush_retro_run(run: List[Tuple[int, float, float]], min_len: int, tag: str) -> None:
            nonlocal retro_violations_recorded
            if len(run) >= min_len:
                retro_violations_recorded += 1
                add_violation(
                    violations,
                    "THROTTLE_CAUSALITY_VIOLATION",
                    name,
                    (
                        f"Craft '{name}' kept throttle >= {thr['throttle_causal_min']:.2f} while "
                        f"decelerating ({tag}) across frames F{run[0][0]}..F{run[-1][0]} "
                        f"(min a_parallel={min(r[2] for r in run):.2f} m/s^2)."
                    ),
                    frame=run[0][0],
                    details={
                        "frame_start": run[0][0],
                        "frame_end": run[-1][0],
                        "max_throttle": max(r[1] for r in run),
                        "min_a_parallel_mps2": min(r[2] for r in run),
                    },
                )

        for i, sample in enumerate(frames):
            fnum = frame_nums[i]
            vel = velocities[i]
            acc = accels[i]
            g_val = v_norm(acc) / G_STD
            if g_val > max_g:
                max_g = g_val
                max_g_frame = fnum

            if i > 0:
                dt = (frame_nums[i] - frame_nums[i - 1]) / fps
                jerk_gps = v_norm(v_sub(acc, accels[i - 1])) / (dt * G_STD)
                if jerk_gps > max_jerk:
                    max_jerk = jerk_gps
                    max_jerk_frame = fnum

            fwd = resolve_forward(sample, fwd_axis)
            a_parallel = v_dot(acc, fwd) if fwd is not None else None
            q_val = tuple(float(c) for c in sample["quat_wxyz"]) if sample.get("quat_wxyz") is not None else None
            lookup[fnum] = {
                "pos": tuple(float(c) for c in sample["pos"]),
                "vel": vel,
                "acc": acc,
                "forward": fwd,
                "quat_wxyz": q_val,
                "bank_deg": sample.get("bank_deg"),
            }

            throttle = sample.get("throttle")
            retro_active = bool(sample.get("retro_active", False))
            if throttle is not None and a_parallel is not None and not retro_active:
                t_val = float(throttle)
                if t_val >= float(thr["throttle_causal_min"]) and a_parallel < float(thr["retrograde_accel_mps2"]):
                    retro_run.append((fnum, t_val, a_parallel))
                else:
                    flush_retro_run(retro_run, int(thr["retrograde_min_run"]), "sustained retrograde")
                    retro_run = []

                if t_val >= float(thr["throttle_causal_min"]) and a_parallel < float(thr["retrograde_strong_mps2"]):
                    strong_retro_run.append((fnum, t_val, a_parallel))
                else:
                    flush_retro_run(strong_retro_run, int(thr["retrograde_strong_min_run"]), "strong retrograde")
                    strong_retro_run = []
            else:
                flush_retro_run(retro_run, int(thr["retrograde_min_run"]), "sustained retrograde")
                flush_retro_run(strong_retro_run, int(thr["retrograde_strong_min_run"]), "strong retrograde")
                retro_run = []
                strong_retro_run = []

        flush_retro_run(retro_run, int(thr["retrograde_min_run"]), "sustained retrograde")
        flush_retro_run(strong_retro_run, int(thr["retrograde_strong_min_run"]), "strong retrograde")

        if max_g > g_limit:
            add_violation(
                violations,
                "MAX_G_EXCEEDED",
                name,
                f"Craft '{name}' reached {max_g:.2f} G at F{max_g_frame}, exceeding limit {g_limit:.2f} G.",
                frame=max_g_frame,
                details={"max_g": round(max_g, 4), "limit_g": g_limit},
            )
        if max_jerk > jerk_limit:
            add_violation(
                violations,
                "JERK_DISCONTINUITY",
                name,
                f"Craft '{name}' jerk {max_jerk:.1f} G/s at F{max_jerk_frame} exceeds C2 limit {jerk_limit:.1f} G/s.",
                frame=max_jerk_frame,
                details={"max_jerk_gps": round(max_jerk, 3), "limit_gps": jerk_limit},
            )

        craft_lookup[name] = lookup
        craft_summaries[name] = {
            "class": craft.get("class", "fighter"),
            "frames": len(frames),
            "max_g": round(max_g, 4),
            "max_g_frame": max_g_frame,
            "g_limit": g_limit,
            "max_jerk_gps": round(max_jerk, 3),
            "max_jerk_frame": max_jerk_frame,
            "throttle_causality_violations": retro_violations_recorded,
        }

    return craft_summaries, craft_lookup


def audit_ordnance(
    items: List[Dict[str, Any]],
    fps: float,
    default_fwd_axis: str,
    thr: Dict[str, Any],
    craft_lookup: Dict[str, Dict[int, Dict[str, Any]]],
    violations: List[Dict[str, Any]],
) -> Dict[str, Any]:
    max_crab_seen = 0.0
    max_cone_seen = 0.0
    max_muzzle_err = 0.0
    max_impact_err = 0.0
    checked = 0

    for item in items:
        checked += 1
        oid = str(item.get("id", f"ordnance_{checked}"))
        wtype = str(item.get("weapon_type", "rocket")).lower()
        fwd_axis = str(item.get("forward_axis", default_fwd_axis))
        traj = item.get("trajectory", [])
        shooter_name = item.get("shooter")
        launch_frame = item.get("launch_frame")
        if launch_frame is None and traj:
            launch_frame = int(traj[0]["frame"])

        shooter_state = None
        if shooter_name and launch_frame is not None:
            shooter_state = craft_lookup.get(str(shooter_name), {}).get(int(launch_frame))

        muzzle = item.get("muzzle_world_at_launch")
        if traj:
            p0 = tuple(float(c) for c in traj[0]["pos"])
            if muzzle is not None:
                m_vec = tuple(float(c) for c in muzzle)
                m_err = v_norm(v_sub(p0, m_vec))
                max_muzzle_err = max(max_muzzle_err, m_err)
                if m_err > float(thr["muzzle_offset_max_m"]):
                    add_violation(
                        violations,
                        "MUZZLE_OFFSET_EXCEEDED",
                        oid,
                        f"Ordnance '{oid}' spawned {m_err:.3f} m from muzzle (limit {thr['muzzle_offset_max_m']} m).",
                        frame=launch_frame,
                        details={"muzzle_offset_m": round(m_err, 4)},
                    )
        else:
            p0 = tuple(float(c) for c in muzzle) if muzzle is not None else None

        shooter_fwd = item.get("shooter_forward_at_launch")
        if shooter_fwd is None and shooter_state is not None:
            shooter_fwd = shooter_state.get("forward")
        elif shooter_fwd is not None:
            shooter_fwd = v_unit(shooter_fwd)

        shooter_vel = item.get("shooter_vel_at_launch")
        if shooter_vel is None and shooter_state is not None:
            shooter_vel = shooter_state.get("vel")
        elif shooter_vel is not None:
            shooter_vel = tuple(float(c) for c in shooter_vel)

        target_pos = item.get("target_hit_pos")
        launch_origin = tuple(float(c) for c in muzzle) if muzzle is not None else p0
        cone_limit = item.get("cone_limit_deg")
        if cone_limit is None:
            cone_limit = float(thr["autocannon_cone_max_deg"] if wtype == "autocannon" else thr["cone_angle_max_deg"])
        else:
            cone_limit = float(cone_limit)

        if target_pos is not None and launch_origin is not None and shooter_fwd is not None:
            to_target = v_sub(target_pos, launch_origin)
            fwd_ang = angle_deg(shooter_fwd, to_target)
            if fwd_ang is not None:
                max_cone_seen = max(max_cone_seen, fwd_ang)
                if fwd_ang > cone_limit:
                    add_violation(
                        violations,
                        "FIRING_CONE_VIOLATION",
                        oid,
                        f"Ordnance '{oid}' target is {fwd_ang:.1f} deg off shooter nose (limit {cone_limit:.1f} deg).",
                        frame=launch_frame,
                        details={"angle_deg": round(fwd_ang, 3), "limit_deg": cone_limit},
                    )
            if shooter_vel is not None and not item.get("turreted", False) and v_norm(shooter_vel) >= 10.0:
                vel_ang = angle_deg(shooter_vel, to_target)
                vel_limit = float(item.get("vel_cone_limit_deg", thr["vel_cone_max_deg"]))
                if vel_ang is not None and vel_ang > vel_limit:
                    add_violation(
                        violations,
                        "FIRING_CONE_VIOLATION",
                        oid,
                        f"Ordnance '{oid}' target is {vel_ang:.1f} deg off shooter velocity vector (limit {vel_limit:.1f} deg).",
                        frame=launch_frame,
                        details={"vel_angle_deg": round(vel_ang, 3), "limit_deg": vel_limit},
                    )

        # Trajectory checks (velocity inheritance + no crab-walking)
        incoming_vel = None
        if len(traj) >= 2 and wtype != "orbital_laser":
            t_frames = [int(p["frame"]) for p in traj]
            if any(t_frames[i] >= t_frames[i + 1] for i in range(len(t_frames) - 1)):
                add_violation(
                    violations,
                    "INVALID_FRAME_ORDER",
                    oid,
                    f"Ordnance '{oid}' trajectory frames must be strictly increasing.",
                )
            else:
                vels, _ = compute_kinematics(traj, fps)
                v0 = vels[0]
                incoming_vel = vels[-1]
                if shooter_vel is not None and shooter_fwd is not None and v_norm(shooter_vel) > 1.0:
                    sv_fwd = v_dot(shooter_vel, shooter_fwd)
                    v0_fwd = v_dot(v0, shooter_fwd)
                    if sv_fwd > 5.0 and v0_fwd < sv_fwd - 5.0:
                        add_violation(
                            violations,
                            "VELOCITY_INHERITANCE_FAILED",
                            oid,
                            (
                                f"Ordnance '{oid}' initial forward speed {v0_fwd:.1f} m/s failed to inherit "
                                f"craft speed {sv_fwd:.1f} m/s."
                            ),
                            frame=launch_frame,
                            details={"ord_fwd_speed": round(v0_fwd, 2), "craft_fwd_speed": round(sv_fwd, 2)},
                        )

                crab_limit = float(item.get("crab_angle_max_deg", thr["crab_angle_max_deg"]))
                worst_crab = 0.0
                worst_crab_frame = t_frames[0]
                for idx, pt in enumerate(traj):
                    ord_fwd = resolve_forward(pt, fwd_axis)
                    if ord_fwd is None:
                        continue
                    c_ang = angle_deg(ord_fwd, vels[idx])
                    if c_ang is not None and c_ang > worst_crab:
                        worst_crab = c_ang
                        worst_crab_frame = t_frames[idx]
                max_crab_seen = max(max_crab_seen, worst_crab)
                if worst_crab > crab_limit:
                    add_violation(
                        violations,
                        "CRAB_WALKING_DETECTED",
                        oid,
                        (
                            f"Ordnance '{oid}' orientation deviated {worst_crab:.2f} deg from instantaneous "
                            f"velocity at F{worst_crab_frame} (limit {crab_limit:.2f} deg)."
                        ),
                        frame=worst_crab_frame,
                        details={"max_crab_deg": round(worst_crab, 3), "limit_deg": crab_limit},
                    )

        # Impact surface error & facing normal
        impact_err = item.get("impact_surface_error_m")
        if impact_err is None and target_pos is not None and item.get("target_surface_nearest") is not None:
            impact_err = v_norm(v_sub(target_pos, item["target_surface_nearest"]))
        if impact_err is not None:
            impact_err_f = float(impact_err)
            max_impact_err = max(max_impact_err, impact_err_f)
            if impact_err_f > float(thr["impact_surface_max_m"]):
                add_violation(
                    violations,
                    "IMPACT_SURFACE_MISSED",
                    oid,
                    f"Ordnance '{oid}' impact point is {impact_err_f:.3f} m from outer armor surface (limit {thr['impact_surface_max_m']} m).",
                    details={"impact_surface_error_m": round(impact_err_f, 4)},
                )

        surf_normal = item.get("target_surface_normal")
        if surf_normal is not None and incoming_vel is None and target_pos is not None and launch_origin is not None:
            incoming_vel = v_sub(target_pos, launch_origin)
        if surf_normal is not None and incoming_vel is not None:
            n_unit = v_unit(surf_normal)
            v_unit_in = v_unit(incoming_vel)
            if n_unit is not None and v_unit_in is not None and v_dot(n_unit, v_unit_in) >= 0.0:
                add_violation(
                    violations,
                    "IMPACT_BACKFACE_OR_INTERNAL",
                    oid,
                    f"Ordnance '{oid}' arrived from behind/inside the target surface normal.",
                )

        expect_exp = item.get("expect_explosion")
        if expect_exp is None:
            expect_exp = wtype in {
                "rocket", "autocannon", "orbital_380", "orbital_120", "orbital_gatling", "orbital_laser", "missile"
            }
        if expect_exp and not bool(item.get("explosion_triggered", True)):
            add_violation(
                violations,
                "MISSING_EXPLOSION_VFX",
                oid,
                f"Ordnance '{oid}' hit target but explosion_triggered=False (swallowed by VFX filter).",
            )

    return {
        "ordnance_checked": checked,
        "max_muzzle_offset_m": round(max_muzzle_err, 4),
        "max_cone_angle_deg": round(max_cone_seen, 3),
        "max_crab_angle_deg": round(max_crab_seen, 3),
        "max_impact_surface_error_m": round(max_impact_err, 4),
    }


def audit_environment_checks(
    data: Dict[str, Any],
    thr: Dict[str, Any],
    violations: List[Dict[str, Any]],
) -> Dict[str, Any]:
    clearances = data.get("clearances", [])
    min_clearance_seen: Optional[float] = None
    for item in clearances:
        dist = float(item["min_distance_m"])
        req = float(item.get("required_clearance_m", thr["min_clearance_m"]))
        pair = item.get("pair", ["A", "B"])
        label = f"{pair[0]}<->{pair[1]}"
        min_clearance_seen = dist if min_clearance_seen is None else min(min_clearance_seen, dist)
        if dist < req or bool(item.get("overlap", False)):
            add_violation(
                violations,
                "CLEARANCE_PENETRATION",
                label,
                f"Pair '{label}' clearance {dist:.3f} m violated required {req:.3f} m (overlap={item.get('overlap', False)}).",
                frame=item.get("frame"),
                details={"min_distance_m": round(dist, 4), "required_m": req},
            )

    zerog_items = data.get("zerog_vfx", [])
    for dom in zerog_items:
        dname = str(dom.get("name", "vdb_domain"))
        g_w = float(dom.get("gravity_weight", 0.0))
        b_d = float(dom.get("buoyancy_density", 0.0))
        b_h = float(dom.get("buoyancy_heat", 0.0))
        if abs(g_w) > 1e-6 or abs(b_d) > 1e-6 or abs(b_h) > 1e-6:
            add_violation(
                violations,
                "ZEROG_PARAMETER_VIOLATION",
                dname,
                f"Zero-G domain '{dname}' has non-zero gravity/buoyancy (gravity={g_w}, density={b_d}, heat={b_h}).",
                details={"gravity_weight": g_w, "buoyancy_density": b_d, "buoyancy_heat": b_h},
            )

    sym_items = data.get("symmetry_checks", [])
    for sym in sym_items:
        sname = str(sym.get("name", "hull"))
        max_gap = float(sym.get("max_gap_m", 0.0))
        tol = float(sym.get("tolerance_m", thr["symmetry_max_gap_m"]))
        if max_gap > tol:
            add_violation(
                violations,
                "ASYMMETRIC_HULL_GAP",
                sname,
                f"Hull '{sname}' mirror gap {max_gap:.3f} m exceeds symmetry tolerance {tol:.3f} m.",
                details={"max_gap_m": round(max_gap, 4), "tolerance_m": tol},
            )

    opening = data.get("opening_state")
    if isinstance(opening, dict):
        active_proj = int(opening.get("active_projectiles", 0))
        min_proj = int(opening.get("min_projectiles", thr["in_medias_res_min_projectiles"]))
        factions = opening.get("factions_firing")
        pre_impacts = int(opening.get("preexisting_impacts", 0))
        reasons = []
        if active_proj < min_proj:
            reasons.append(f"active_projectiles={active_proj} < {min_proj}")
        if factions is not None and len(factions) < 2:
            reasons.append(f"factions_firing={len(factions)} < 2")
        if pre_impacts < 1:
            reasons.append("preexisting_impacts < 1")
        if reasons:
            add_violation(
                violations,
                "STAGED_OPENING_SILENCE",
                "opening_state",
                f"F0001 failed In Medias Res check: {', '.join(reasons)}.",
                frame=int(opening.get("frame", 1)),
            )

    return {
        "clearance_pairs_checked": len(clearances),
        "min_clearance_seen_m": round(min_clearance_seen, 4) if min_clearance_seen is not None else None,
        "zerog_domains_checked": len(zerog_items),
        "symmetry_checked": len(sym_items),
    }


def _compute_local_bank_deg(sample: Dict[str, Any], fwd_axis: str = "+Y") -> Optional[float]:
    if sample.get("bank_deg") is not None:
        return float(sample["bank_deg"])
    q = sample.get("quat_wxyz")
    if q is None:
        return None
    fwd_base = AXIS_VECTORS.get(fwd_axis.upper(), (0.0, 1.0, 0.0))
    fwd = v_unit(quat_rotate_vec(q, fwd_base))
    right = v_unit(quat_rotate_vec(q, (1.0, 0.0, 0.0)))
    up_body = v_unit(quat_rotate_vec(q, (0.0, 0.0, 1.0)))
    if fwd is None or right is None or up_body is None:
        return None
    world_up = (0.0, 0.0, 1.0)
    dot_fu = v_dot(world_up, fwd)
    ref_up = v_unit(v_sub(world_up, v_scale(fwd, dot_fu)))
    if ref_up is None:
        return None
    return math.degrees(math.atan2(-v_dot(right, ref_up), v_dot(up_body, ref_up)))


def _segment_sync_min_dist(
    p0: Tuple[float, float, float],
    p1: Tuple[float, float, float],
    q0: Tuple[float, float, float],
    q1: Tuple[float, float, float],
) -> float:
    """Minimum distance between synchronized linear interpolants p(s) and q(s) for s in [0, 1]."""
    d0 = v_sub(p0, q0)
    dd = v_sub(v_sub(p1, p0), v_sub(q1, q0))
    dd2 = v_dot(dd, dd)
    if dd2 < 1e-12:
        return v_norm(d0)
    s = max(0.0, min(1.0, -v_dot(d0, dd) / dd2))
    diff = v_add(d0, v_scale(dd, s))
    return v_norm(diff)


def audit_thruster_allocation(
    data: Dict[str, Any],
    fps: float,
    thr: Dict[str, Any],
    violations: List[Dict[str, Any]],
) -> Dict[str, Any]:
    alloc_items: List[Dict[str, Any]] = list(data.get("thruster_allocations", []))
    for craft in data.get("crafts", []):
        if isinstance(craft.get("thruster_allocation"), dict):
            item = dict(craft["thruster_allocation"])
            item.setdefault("craft", craft.get("name", "unnamed_craft"))
            alloc_items.append(item)
        elif craft.get("thrusters") and any("thruster_u" in f or "u" in f for f in craft.get("frames", [])):
            alloc_items.append({
                "craft": craft.get("name", "unnamed_craft"),
                "mass_kg": craft.get("mass_kg"),
                "inertia_kgm2": craft.get("inertia_kgm2"),
                "thrusters": craft["thrusters"],
                "frames": craft["frames"],
            })

    res_limit = float(thr["thruster_residual_max_rel"])
    roll_alpha_thr = float(thr["roll_accel_sync_min_rad_s2"])
    u_active_min = float(thr["rcs_active_min_u"])
    u_idle_max = float(thr["rcs_idle_max_u"])
    idle_alpha_max = float(thr["attitude_idle_alpha_max_rad_s2"])
    idle_omega_max = float(thr["attitude_idle_omega_max_rad_s"])
    ventral_arm_limit = float(thr["ventral_parasitic_arm_max_m"])

    overall_max_res = 0.0
    overall_max_arm = 0.0
    total_roll_desyncs = 0

    for item in alloc_items:
        cname = str(item.get("craft", "unnamed_craft"))
        frames = item.get("frames", [])
        if not frames:
            continue

        specs = ts.parse_thrusters(item["thrusters"]) if item.get("thrusters") else None
        kin_override = None
        if (
            specs is not None
            and item.get("mass_kg") is not None
            and item.get("inertia_kgm2") is not None
            and len(frames) >= 3
            and all("pos" in f and "quat_wxyz" in f for f in frames)
        ):
            times = (
                [float(f["time_s"]) for f in frames]
                if all("time_s" in f for f in frames)
                else [float(f.get("frame", idx + 1)) / fps for idx, f in enumerate(frames)]
            )
            kin_override = ts.compute_body_kinematics(
                [f["pos"] for f in frames],
                [f["quat_wxyz"] for f in frames],
                times,
            )
            inertia_mat = ts._normalize_inertia(item["inertia_kgm2"])
            mass_kg = float(item["mass_kg"])
        else:
            inertia_mat = None
            mass_kg = 0.0

        roll_pos_names = list(item.get("roll_pos_thrusters", []))
        roll_neg_names = list(item.get("roll_neg_thrusters", []))
        rot_names: List[str] = []
        trans_names: List[str] = []
        spec_by_name: Dict[str, ts.ThrusterSpec] = {}
        f_cap_sum = 1.0
        t_cap_sum = 1.0
        if specs is not None:
            spec_by_name = {sp.name: sp for sp in specs}
            f_cap_sum = max(1.0, sum(sp.max_force_n for sp in specs))
            t_cap_sum = max(1.0, sum(v_norm(sp.torque_unit_nm()) for sp in specs))
            for sp in specs:
                if sp.kind == "rcs_rot":
                    rot_names.append(sp.name)
                    ty = sp.torque_unit_nm()[1]
                    if not item.get("roll_pos_thrusters") and ty > 0.5 * sp.max_force_n:
                        roll_pos_names.append(sp.name)
                    if not item.get("roll_neg_thrusters") and ty < -0.5 * sp.max_force_n:
                        roll_neg_names.append(sp.name)
                elif sp.kind == "rcs_trans":
                    trans_names.append(sp.name)
        f_floor = max(1.0, 1e-4 * f_cap_sum)
        t_floor = max(1.0, 1e-4 * t_cap_sum)

        res_bad_frames: List[Tuple[int, float]] = []
        roll_desync_frames: List[Tuple[int, str]] = []
        idle_lit_frames: List[Tuple[int, float]] = []
        ventral_bad_frames: List[Tuple[int, float]] = []

        for idx, fr in enumerate(frames):
            fnum = int(fr.get("frame", idx + 1))
            u_map = fr.get("thruster_u", fr.get("u", {}))

            if kin_override is not None and inertia_mat is not None:
                ab = kin_override["acc_body"][idx]
                wb = kin_override["omega_body"][idx]
                alp = kin_override["alpha_body"][idx]
                f_req = v_scale(ab, mass_kg)
                iw = ts._mat3_mul_vec(inertia_mat, wb)
                ialp = ts._mat3_mul_vec(inertia_mat, alp)
                tau_req = v_add(ialp, ts._v_cross(wb, iw))
            else:
                f_req = tuple(float(c) for c in fr.get("force_req_n", (0.0, 0.0, 0.0)))
                tau_req = tuple(float(c) for c in fr.get("torque_req_nm", (0.0, 0.0, 0.0)))
                wb = tuple(float(c) for c in fr.get("omega_body_rad_s", (0.0, 0.0, 0.0)))
                alp = tuple(float(c) for c in fr.get("alpha_body_rad_s2", (0.0, fr.get("alpha_y_rad_s2", 0.0), 0.0)))

            if specs is not None and isinstance(u_map, dict) and u_map:
                f_alloc = [0.0, 0.0, 0.0]
                t_alloc = [0.0, 0.0, 0.0]
                f_trans = [0.0, 0.0, 0.0]
                t_trans = [0.0, 0.0, 0.0]
                for sp in specs:
                    uk = float(u_map.get(sp.name, 0.0))
                    fk = sp.force_unit_n()
                    tk = sp.torque_unit_nm()
                    for ax in range(3):
                        f_alloc[ax] += uk * fk[ax]
                        t_alloc[ax] += uk * tk[ax]
                    if sp.kind == "rcs_trans":
                        for ax in range(3):
                            f_trans[ax] += uk * fk[ax]
                            t_trans[ax] += uk * tk[ax]
                f_err = v_norm(v_sub(tuple(f_alloc), f_req))
                t_err = v_norm(v_sub(tuple(t_alloc), tau_req))
                w_rel = max(f_err / max(v_norm(f_req), f_floor), t_err / max(v_norm(tau_req), t_floor))
                trans_fn = v_norm(tuple(f_trans))
                arm_m = (v_norm(tuple(t_trans)) / trans_fn) if trans_fn > 10.0 else 0.0
            else:
                if fr.get("wrench_residual_rel") is not None:
                    w_rel = float(fr["wrench_residual_rel"])
                elif "force_alloc_n" in fr and "torque_alloc_nm" in fr:
                    f_alloc_v = tuple(float(c) for c in fr["force_alloc_n"])
                    t_alloc_v = tuple(float(c) for c in fr["torque_alloc_nm"])
                    w_rel = max(
                        v_norm(v_sub(f_alloc_v, f_req)) / max(v_norm(f_req), f_floor),
                        v_norm(v_sub(t_alloc_v, tau_req)) / max(v_norm(tau_req), t_floor),
                    )
                else:
                    w_rel = 0.0
                if fr.get("rcs_trans_effective_arm_m") is not None:
                    arm_m = float(fr["rcs_trans_effective_arm_m"])
                elif fr.get("ventral_parasitic_torque_nm") is not None and fr.get("ventral_force_n") is not None:
                    vf = float(fr["ventral_force_n"])
                    arm_m = abs(float(fr["ventral_parasitic_torque_nm"])) / vf if vf > 10.0 else 0.0
                else:
                    arm_m = 0.0

            overall_max_res = max(overall_max_res, w_rel)
            if w_rel > res_limit:
                res_bad_frames.append((fnum, w_rel))

            overall_max_arm = max(overall_max_arm, arm_m)
            if arm_m > ventral_arm_limit:
                ventral_bad_frames.append((fnum, arm_m))

            # Roll-RCS synchronization check
            if isinstance(u_map, dict) and (roll_pos_names or roll_neg_names):
                u_pos = max((float(u_map.get(n, 0.0)) for n in roll_pos_names), default=0.0)
                u_neg = max((float(u_map.get(n, 0.0)) for n in roll_neg_names), default=0.0)
            elif "roll_rcs_pos" in fr or "roll_rcs_neg" in fr:
                u_pos = float(fr.get("roll_rcs_pos", 0.0))
                u_neg = float(fr.get("roll_rcs_neg", 0.0))
            else:
                u_pos = None
                u_neg = None

            alpha_y = float(alp[1])
            if u_pos is not None and u_neg is not None:
                if specs is not None and abs(tau_req[1]) > 1.0:
                    tau_pos_c = sum(
                        float(u_map.get(n, 0.0)) * spec_by_name[n].torque_unit_nm()[1]
                        for n in roll_pos_names
                        if n in spec_by_name
                    )
                    tau_neg_c = sum(
                        -float(u_map.get(n, 0.0)) * spec_by_name[n].torque_unit_nm()[1]
                        for n in roll_neg_names
                        if n in spec_by_name
                    )
                    pos_lit = (u_pos > 1e-4) and (tau_pos_c >= 0.5 * abs(tau_req[1]))
                    neg_lit = (u_neg > 1e-4) and (tau_neg_c >= 0.5 * abs(tau_req[1]))
                else:
                    pos_lit = u_pos >= u_active_min
                    neg_lit = u_neg >= u_active_min

                if alpha_y > roll_alpha_thr:
                    if not pos_lit or u_neg > u_idle_max:
                        roll_desync_frames.append((fnum, f"+roll alpha_y={alpha_y:.3f} u_pos={u_pos:.4f} u_neg={u_neg:.4f}"))
                elif alpha_y < -roll_alpha_thr:
                    if not neg_lit or u_pos > u_idle_max:
                        roll_desync_frames.append((fnum, f"-roll alpha_y={alpha_y:.3f} u_pos={u_pos:.4f} u_neg={u_neg:.4f}"))

            # Steady zero-angular-acceleration cruise check: all attitude RCS extinguished
            if v_norm(alp) <= idle_alpha_max and v_norm(wb) <= idle_omega_max:
                if isinstance(u_map, dict) and rot_names:
                    max_rot = max((float(u_map.get(n, 0.0)) for n in rot_names), default=0.0)
                elif u_pos is not None and u_neg is not None:
                    max_rot = max(u_pos, u_neg)
                else:
                    max_rot = 0.0
                if max_rot > u_idle_max:
                    idle_lit_frames.append((fnum, max_rot))

        if res_bad_frames:
            worst_f, worst_r = max(res_bad_frames, key=lambda x: x[1])
            add_violation(
                violations,
                "THRUSTER_RESIDUAL_EXCEEDED",
                cname,
                f"Craft '{cname}' thruster allocation residual peaked at {100.0 * worst_r:.2f}% at F{worst_f} (limit {100.0 * res_limit:.2f}%).",
                frame=worst_f,
                details={"max_residual_rel": round(worst_r, 6), "bad_frame_count": len(res_bad_frames)},
            )
        if ventral_bad_frames:
            worst_f, worst_arm = max(ventral_bad_frames, key=lambda x: x[1])
            add_violation(
                violations,
                "VENTRAL_RCS_PARASITIC_TORQUE",
                cname,
                f"Craft '{cname}' translational/ventral RCS exerted parasitic lever arm {worst_arm:.3f} m at F{worst_f} (limit {ventral_arm_limit:.3f} m).",
                frame=worst_f,
                details={"max_effective_arm_m": round(worst_arm, 4), "bad_frame_count": len(ventral_bad_frames)},
            )
        if roll_desync_frames:
            total_roll_desyncs += len(roll_desync_frames)
            first_f, reason = roll_desync_frames[0]
            add_violation(
                violations,
                "ROLL_RCS_DESYNC",
                cname,
                f"Craft '{cname}' wingtip roll RCS desynchronized from roll acceleration at F{first_f} ({reason}; {len(roll_desync_frames)} frames).",
                frame=first_f,
                details={"desync_frames": [f for f, _ in roll_desync_frames[:16]], "desync_count": len(roll_desync_frames)},
            )
        if idle_lit_frames:
            first_f, worst_u = max(idle_lit_frames, key=lambda x: x[1])
            add_violation(
                violations,
                "ATTITUDE_RCS_NOT_EXTINGUISHED",
                cname,
                f"Craft '{cname}' kept attitude RCS active (u={worst_u:.3f}) during zero-angular-acceleration cruise at F{first_f}.",
                frame=first_f,
                details={"max_idle_u": round(worst_u, 4), "idle_lit_count": len(idle_lit_frames)},
            )

    return {
        "crafts_checked": len(alloc_items),
        "max_wrench_residual_rel": round(overall_max_res, 6),
        "max_rcs_trans_effective_arm_m": round(overall_max_arm, 4),
        "roll_desync_frames": total_roll_desyncs,
    }


def audit_threat_triggered_evasion(
    data: Dict[str, Any],
    fps: float,
    default_fwd_axis: str,
    thr: Dict[str, Any],
    craft_lookup: Dict[str, Dict[int, Dict[str, Any]]],
    violations: List[Dict[str, Any]],
) -> Dict[str, Any]:
    checks: List[Dict[str, Any]] = list(data.get("evasion_checks", []))
    for craft in data.get("crafts", []):
        if isinstance(craft.get("evasion_check"), dict):
            chk = dict(craft["evasion_check"])
            chk.setdefault("craft", craft.get("name", "unnamed_craft"))
            checks.append(chk)

    roll_rate_trig = float(thr["evasion_roll_rate_trigger_deg_s"])
    lat_g_trig = float(thr["evasion_lat_g_trigger"])
    steady_roll_rate_max = float(thr["evasion_steady_roll_rate_max_deg_s"])
    steady_lat_g_max = float(thr["evasion_steady_lat_g_max"])
    default_miss_max = float(thr["evasion_threat_max_miss_m"])
    default_min_threats = int(thr["evasion_min_threats_per_window"])
    lookback_f = max(1, int(round(float(thr["evasion_window_lookback_s"]) * fps)))
    lookahead_f = max(1, int(round(float(thr["evasion_window_lookahead_s"]) * fps)))

    total_windows = 0
    threatless_windows = 0

    for chk in checks:
        cname = str(chk.get("craft", "unnamed_craft"))
        c_frames_map = craft_lookup.get(cname, {})
        craft_obj = next((c for c in data.get("crafts", []) if c.get("name") == cname), None)
        fwd_axis = str(chk.get("forward_axis", craft_obj.get("forward_axis", default_fwd_axis) if craft_obj else default_fwd_axis))
        raw_frames = craft_obj.get("frames", []) if craft_obj else []
        if not raw_frames:
            continue

        fr_range = chk.get("frame_range")
        if fr_range and len(fr_range) == 2:
            f0, f1 = int(fr_range[0]), int(fr_range[1])
            eval_frames = [s for s in raw_frames if f0 <= int(s["frame"]) <= f1]
        else:
            eval_frames = list(raw_frames)
        if not eval_frames:
            continue

        # In zero-G space there is no universal horizon: holding a steady constant bank
        # with near-zero roll angular velocity and near-zero lateral G is inertial cruise,
        # NOT a maneuver. Measure per-frame roll rate from unwrapped bank angles.
        bank_series: List[Optional[float]] = [_compute_local_bank_deg(s, fwd_axis) for s in eval_frames]
        bank_unwrapped: List[Optional[float]] = []
        prev_b: Optional[float] = None
        for b_val in bank_series:
            if b_val is None:
                bank_unwrapped.append(None)
                continue
            if prev_b is not None:
                diff = b_val - prev_b
                while diff > 180.0:
                    diff -= 360.0
                while diff < -180.0:
                    diff += 360.0
                b_val = prev_b + diff
            bank_unwrapped.append(b_val)
            prev_b = b_val

        per_frame_flags: List[Tuple[int, bool, bool]] = []  # (frame, is_maneuver, is_steady)
        n_ev = len(eval_frames)
        for idx_s, sample in enumerate(eval_frames):
            fnum = int(sample["frame"])
            st = c_frames_map.get(fnum, {})
            vel = st.get("vel", (0.0, 0.0, 0.0))
            acc = st.get("acc", (0.0, 0.0, 0.0))
            v_unit_vec = v_unit(vel)
            if v_unit_vec is not None:
                a_par = v_dot(acc, v_unit_vec)
                lat_g = v_norm(v_sub(acc, v_scale(v_unit_vec, a_par))) / G_STD
            else:
                lat_g = v_norm(acc) / G_STD

            roll_rate_abs = 0.0
            if n_ev >= 2 and bank_unwrapped[idx_s] is not None:
                i_lo = max(0, idx_s - 1)
                i_hi = min(n_ev - 1, idx_s + 1)
                b_lo = bank_unwrapped[i_lo]
                b_hi = bank_unwrapped[i_hi]
                df = int(eval_frames[i_hi]["frame"]) - int(eval_frames[i_lo]["frame"])
                if b_lo is not None and b_hi is not None and df > 0:
                    roll_rate_abs = abs((b_hi - b_lo) * fps / float(df))

            is_maneuver = (roll_rate_abs > roll_rate_trig) or (lat_g > lat_g_trig)
            is_steady = (roll_rate_abs <= steady_roll_rate_max) and (lat_g <= steady_lat_g_max)
            per_frame_flags.append((fnum, is_maneuver, is_steady))

        min_steady_frac = chk.get("min_steady_fraction")
        if min_steady_frac is not None:
            steady_cnt = sum(1 for _, _, st_ok in per_frame_flags if st_ok)
            steady_frac = steady_cnt / max(1, len(per_frame_flags))
            if steady_frac < float(min_steady_frac):
                add_violation(
                    violations,
                    "THREATLESS_EVASION_DETECTED",
                    cname,
                    f"Craft '{cname}' steady non-threat cruise fraction {steady_frac:.2%} below required {float(min_steady_frac):.2%}.",
                    frame=per_frame_flags[0][0],
                    details={"steady_fraction": round(steady_frac, 4), "min_steady_fraction": float(min_steady_frac)},
                )

        if chk.get("maneuver_windows"):
            windows = [(int(w[0]), int(w[1])) for w in chk["maneuver_windows"]]
        else:
            raw_wins: List[Tuple[int, int]] = []
            cur_start: Optional[int] = None
            cur_end: Optional[int] = None
            for fnum, is_man, _ in per_frame_flags:
                if is_man:
                    if cur_start is None:
                        cur_start = fnum
                    cur_end = fnum
                elif cur_start is not None and cur_end is not None:
                    raw_wins.append((cur_start, cur_end))
                    cur_start = None
                    cur_end = None
            if cur_start is not None and cur_end is not None:
                raw_wins.append((cur_start, cur_end))
            # Merge tiny <=2 frame gaps and require >=2 frames
            merged: List[Tuple[int, int]] = []
            for ws, we in raw_wins:
                if merged and ws - merged[-1][1] <= 3:
                    merged[-1] = (merged[-1][0], we)
                else:
                    merged.append((ws, we))
            windows = [(ws, we) for ws, we in merged if (we - ws + 1) >= 2]

        threats = chk.get("threats", data.get("threats", []))
        miss_limit = float(chk.get("max_straight_miss_m", default_miss_max))
        min_threats = int(chk.get("min_threats_per_window", default_min_threats))
        first_f = int(eval_frames[0]["frame"])

        for ws, we in windows:
            total_windows += 1
            f_ref = max(first_f, ws - 1)
            ref_st = c_frames_map.get(f_ref) or c_frames_map.get(ws)
            if ref_st is None:
                continue
            p_ref = ref_st["pos"]
            v_ref = ref_st["vel"]

            def straight_pos(fr_num: int) -> Tuple[float, float, float]:
                return v_add(p_ref, v_scale(v_ref, (fr_num - f_ref) / fps))

            matched = 0
            best_miss: Optional[float] = None
            w_lo = ws - lookback_f
            w_hi = we + lookahead_f
            for th in threats:
                if th.get("min_distance_to_straight_path_m") is not None:
                    tf = int(th.get("closest_frame", th.get("frame", ws)))
                    if w_lo <= tf <= w_hi:
                        d_m = float(th["min_distance_to_straight_path_m"])
                        best_miss = d_m if best_miss is None else min(best_miss, d_m)
                        if d_m <= miss_limit:
                            matched += 1
                    continue

                t_traj = th.get("trajectory", [])
                if not t_traj:
                    continue
                t_pts = [(int(pt["frame"]), tuple(float(c) for c in pt["pos"])) for pt in t_traj]
                th_min = float("inf")
                for k_idx in range(len(t_pts)):
                    tf0, q0 = t_pts[k_idx]
                    if k_idx + 1 < len(t_pts):
                        tf1, q1 = t_pts[k_idx + 1]
                        if tf1 < w_lo or tf0 > w_hi:
                            continue
                        d_seg = _segment_sync_min_dist(straight_pos(tf0), straight_pos(tf1), q0, q1)
                        th_min = min(th_min, d_seg)
                    elif w_lo <= tf0 <= w_hi:
                        th_min = min(th_min, v_norm(v_sub(straight_pos(tf0), q0)))
                if not math.isinf(th_min):
                    best_miss = th_min if best_miss is None else min(best_miss, th_min)
                    if th_min <= miss_limit:
                        matched += 1

            if matched < min_threats:
                threatless_windows += 1
                add_violation(
                    violations,
                    "THREATLESS_EVASION_DETECTED",
                    cname,
                    (
                        f"Craft '{cname}' executed evasive maneuver F{ws}..F{we} with only {matched} "
                        f"incoming threat(s) within {miss_limit:.1f} m (required >= {min_threats}; "
                        f"closest={best_miss:.2f} m)."
                        if best_miss is not None
                        else f"Craft '{cname}' executed evasive maneuver F{ws}..F{we} in empty space with 0 incoming threats."
                    ),
                    frame=ws,
                    details={
                        "window": [ws, we],
                        "matched_threats": matched,
                        "required_threats": min_threats,
                        "closest_miss_m": round(best_miss, 3) if best_miss is not None else None,
                    },
                )

    return {
        "segments_checked": len(checks),
        "maneuver_windows_checked": total_windows,
        "threatless_windows": threatless_windows,
    }


def audit_muzzle_back_penetration(
    data: Dict[str, Any],
    default_fwd_axis: str,
    thr: Dict[str, Any],
    craft_lookup: Dict[str, Dict[int, Dict[str, Any]]],
    violations: List[Dict[str, Any]],
) -> Dict[str, Any]:
    tol = float(thr["muzzle_back_tol_m"])
    checked = 0
    worst_penetration = 0.0

    ord_items = data.get("ordnance", data.get("weapons", []))
    for idx_o, item in enumerate(ord_items):
        oid = str(item.get("id", f"ordnance_{idx_o + 1}"))
        shooter = item.get("shooter")
        fwd_axis = str(item.get("forward_axis", default_fwd_axis))
        min_safe_y = item.get("min_safe_local_y")
        traj = item.get("trajectory", [])
        item_streak = item.get("streak_length_m")

        item_has_clip = (
            item.get("min_local_y") is not None
            or item.get("s_tail") is not None
            or item_streak is not None
            or any(
                "s_tail" in pt or "tail_pos" in pt or "tail_world" in pt or "min_local_y" in pt or "streak_length_m" in pt
                for pt in traj
            )
        )
        if not item_has_clip:
            continue
        checked += 1

        if item.get("min_local_y") is not None:
            safe_lim = float(min_safe_y if min_safe_y is not None else 0.0)
            y_val = float(item["min_local_y"])
            if y_val < safe_lim - tol:
                pen = safe_lim - y_val
                worst_penetration = max(worst_penetration, pen)
                add_violation(
                    violations,
                    "MUZZLE_BACK_PENETRATION",
                    oid,
                    f"Ordnance '{oid}' min local axial extent {y_val:.3f} m penetrated behind safe limit {safe_lim:.3f} m.",
                    frame=item.get("launch_frame"),
                    details={"min_local_y": round(y_val, 4), "min_safe_local_y": safe_lim},
                )

        bad_frame: Optional[int] = None
        bad_pen = 0.0
        bad_msg = ""
        for pt in traj:
            fnum = int(pt["frame"])
            if "s_tail" in pt and pt["s_tail"] is not None:
                stail = float(pt["s_tail"])
                if stail < -1e-4:
                    pen = -stail
                    if pen > bad_pen:
                        bad_pen = pen
                        bad_frame = fnum
                        bad_msg = f"s_tail={stail:.3f} m < 0"

            if "min_local_y" in pt and pt["min_local_y"] is not None:
                safe_lim = float(pt.get("min_safe_local_y", min_safe_y if min_safe_y is not None else 0.0))
                y_val = float(pt["min_local_y"])
                if y_val < safe_lim - tol:
                    pen = safe_lim - y_val
                    if pen > bad_pen:
                        bad_pen = pen
                        bad_frame = fnum
                        bad_msg = f"min_local_y={y_val:.3f} m < {safe_lim:.3f} m"

            tail_pos = pt.get("tail_pos", pt.get("tail_world"))
            if tail_pos is None and (pt.get("streak_length_m") is not None or item_streak is not None):
                slen = float(pt.get("streak_length_m", item_streak))
                ord_fwd = resolve_forward(pt, fwd_axis)
                if ord_fwd is not None and "pos" in pt:
                    tail_pos = v_sub(tuple(float(c) for c in pt["pos"]), v_scale(ord_fwd, slen))

            if tail_pos is not None:
                t_vec = tuple(float(c) for c in tail_pos)
                st = craft_lookup.get(str(shooter), {}).get(fnum) if shooter else None
                muzzle_now = pt.get("muzzle_world")
                if muzzle_now is not None and st is not None and st.get("forward") is not None:
                    ahead = v_dot(v_sub(t_vec, tuple(float(c) for c in muzzle_now)), st["forward"])
                    if ahead < -tol:
                        pen = -ahead
                        if pen > bad_pen:
                            bad_pen = pen
                            bad_frame = fnum
                            bad_msg = f"tail {ahead:.3f} m behind moving muzzle"
                elif min_safe_y is not None and st is not None and st.get("forward") is not None:
                    y_loc = v_dot(v_sub(t_vec, st["pos"]), st["forward"])
                    if y_loc < float(min_safe_y) - tol:
                        pen = float(min_safe_y) - y_loc
                        if pen > bad_pen:
                            bad_pen = pen
                            bad_frame = fnum
                            bad_msg = f"tail local_y={y_loc:.3f} m < safe {float(min_safe_y):.3f} m"

        if bad_frame is not None:
            worst_penetration = max(worst_penetration, bad_pen)
            add_violation(
                violations,
                "MUZZLE_BACK_PENETRATION",
                oid,
                f"Ordnance '{oid}' tracer/flash penetrated behind muzzle/fuselage at F{bad_frame} ({bad_msg}).",
                frame=bad_frame,
                details={"penetration_m": round(bad_pen, 4)},
            )

    clips = data.get("muzzle_clips", data.get("muzzle_flashes", []))
    for idx_c, clip in enumerate(clips):
        checked += 1
        cname = str(clip.get("name", f"muzzle_clip_{idx_c + 1}"))
        fnum = clip.get("frame")
        if clip.get("s_tail") is not None and float(clip["s_tail"]) < -1e-4:
            pen = -float(clip["s_tail"])
            worst_penetration = max(worst_penetration, pen)
            add_violation(
                violations,
                "MUZZLE_BACK_PENETRATION",
                cname,
                f"Muzzle clip '{cname}' s_tail={float(clip['s_tail']):.3f} m < 0 at F{fnum}.",
                frame=fnum,
            )
        elif clip.get("min_local_y") is not None:
            safe_lim = float(clip.get("min_safe_local_y", 0.0))
            y_val = float(clip["min_local_y"])
            if y_val < safe_lim - tol:
                pen = safe_lim - y_val
                worst_penetration = max(worst_penetration, pen)
                add_violation(
                    violations,
                    "MUZZLE_BACK_PENETRATION",
                    cname,
                    f"Muzzle flash/tracer '{cname}' penetrated to local_y={y_val:.3f} m < {safe_lim:.3f} m at F{fnum}.",
                    frame=fnum,
                    details={"min_local_y": round(y_val, 4), "min_safe_local_y": safe_lim},
                )

    return {
        "items_checked": checked,
        "worst_penetration_m": round(worst_penetration, 4),
    }


def _extract_fx_first_frame(item: Dict[str, Any]) -> Optional[int]:
    for key in ("fx_first_frame", "first_fx_frame", "explosion_frame", "breach_frame", "vfx_first_frame"):
        if item.get(key) is not None:
            return int(item[key])
    if item.get("fx_frames"):
        return min(int(f) for f in item["fx_frames"])
    return None


def audit_impact_causality(
    data: Dict[str, Any],
    violations: List[Dict[str, Any]],
) -> Dict[str, Any]:
    checked = 0
    premature_count = 0
    unattributed_count = 0

    ord_items = data.get("ordnance", data.get("weapons", []))
    ord_by_id: Dict[str, Dict[str, Any]] = {}
    for idx_o, item in enumerate(ord_items):
        oid = str(item.get("id", f"ordnance_{idx_o + 1}"))
        ord_by_id[oid] = item
        imp_f = item.get("impact_frame")
        if imp_f is None and item.get("trajectory") and item.get("explosion_triggered") is True:
            imp_f = int(item["trajectory"][-1]["frame"])
        fx_f = _extract_fx_first_frame(item)
        if imp_f is not None and fx_f is not None:
            checked += 1
            imp_i = int(imp_f)
            if fx_f < imp_i:
                premature_count += 1
                add_violation(
                    violations,
                    "PREMATURE_DETONATION",
                    oid,
                    f"Ordnance '{oid}' FX activated at F{fx_f} before impact_frame F{imp_i} ({imp_i - fx_f} frame(s) early).",
                    frame=fx_f,
                    details={"fx_first_frame": fx_f, "impact_frame": imp_i, "lead_frames": imp_i - fx_f},
                )

    events = data.get("impact_events", data.get("vfx_events", []))
    for idx_e, ev in enumerate(events):
        if bool(ev.get("preexisting", False)):
            continue
        checked += 1
        ename = str(ev.get("name", ev.get("id", f"impact_event_{idx_e + 1}")))
        ev_f = int(ev.get("fx_first_frame", ev.get("frame")))
        pid = ev.get("projectile_id", ev.get("ordnance_id"))
        imp_f = ev.get("impact_frame")

        if pid is not None:
            ord_item = ord_by_id.get(str(pid))
            if ord_item is None:
                unattributed_count += 1
                add_violation(
                    violations,
                    "UNATTRIBUTED_IMPACT_VFX",
                    ename,
                    f"Impact VFX '{ename}' at F{ev_f} references unknown projectile '{pid}'.",
                    frame=ev_f,
                )
                continue
            if imp_f is None:
                imp_f = ord_item.get("impact_frame")
                if imp_f is None and ord_item.get("trajectory"):
                    imp_f = int(ord_item["trajectory"][-1]["frame"])
        elif imp_f is None:
            unattributed_count += 1
            add_violation(
                violations,
                "UNATTRIBUTED_IMPACT_VFX",
                ename,
                f"Impact VFX '{ename}' at F{ev_f} has no linked incoming projectile or impact_frame (ghost spark/explosion).",
                frame=ev_f,
            )
            continue

        if imp_f is not None and ev_f < int(imp_f):
            premature_count += 1
            add_violation(
                violations,
                "PREMATURE_DETONATION",
                ename,
                f"Impact VFX '{ename}' activated at F{ev_f} before impact_frame F{int(imp_f)}.",
                frame=ev_f,
                details={"fx_first_frame": ev_f, "impact_frame": int(imp_f), "projectile_id": pid},
            )

    return {
        "events_checked": checked,
        "premature_detonations": premature_count,
        "unattributed_vfx": unattributed_count,
    }


def run_audit(data: Dict[str, Any]) -> Dict[str, Any]:
    """Run all physics, ballistics, and VFX audits on canonical telemetry dict."""
    meta = data.get("meta", {})
    fps = float(meta.get("fps", 24.0))
    default_fwd_axis = str(meta.get("forward_axis", "+Y"))

    thr = dict(DEFAULT_THRESHOLDS)
    if isinstance(data.get("thresholds"), dict):
        thr.update(data["thresholds"])

    violations: List[Dict[str, Any]] = []
    craft_summaries, craft_lookup = audit_crafts(
        data.get("crafts", []), fps, default_fwd_axis, thr, violations
    )
    ordnance_items = data.get("ordnance", data.get("weapons", []))
    ordnance_summary = audit_ordnance(
        ordnance_items, fps, default_fwd_axis, thr, craft_lookup, violations
    )
    env_summary = audit_environment_checks(data, thr, violations)
    thruster_summary = audit_thruster_allocation(data, fps, thr, violations)
    evasion_summary = audit_threat_triggered_evasion(
        data, fps, default_fwd_axis, thr, craft_lookup, violations
    )
    muzzle_summary = audit_muzzle_back_penetration(
        data, default_fwd_axis, thr, craft_lookup, violations
    )
    causality_summary = audit_impact_causality(data, violations)

    status = "PASS" if not violations else "FAIL"
    return {
        "status": status,
        "violation_count": len(violations),
        "meta": {"fps": fps, "forward_axis": default_fwd_axis},
        "crafts": craft_summaries,
        "ordnance": ordnance_summary,
        "environment": env_summary,
        "thruster_allocation": thruster_summary,
        "threat_triggered_evasion": evasion_summary,
        "muzzle_back_penetration": muzzle_summary,
        "impact_causality": causality_summary,
        "violations": violations,
    }


def _world_bvh_from_object(obj: Any, depsgraph: Any) -> Any:
    import bmesh
    from mathutils.bvhtree import BVHTree

    bm = bmesh.new()
    eo = obj.evaluated_get(depsgraph)
    me = eo.to_mesh()
    bm.from_mesh(me)
    eo.to_mesh_clear()
    bm.transform(obj.matrix_world)
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    bvh = BVHTree.FromBMesh(bm)
    bm.free()
    return bvh


def extract_telemetry_from_blender(blend_path: Path, config: Dict[str, Any]) -> Dict[str, Any]:
    """Open .blend inside headless Blender 5.x and build canonical telemetry dict."""
    import bpy
    import bmesh
    from mathutils import Vector
    from mathutils.bvhtree import BVHTree

    bpy.ops.wm.open_mainfile(filepath=str(blend_path), load_ui=False, use_scripts=False)
    scene = bpy.context.scene
    fps = float(config.get("fps", scene.render.fps / max(1.0, scene.render.fps_base)))
    frame_start = int(config.get("frame_start", scene.frame_start))
    frame_end = int(config.get("frame_end", scene.frame_end))
    step = max(1, int(config.get("step", 1)))

    telemetry: Dict[str, Any] = {
        "meta": {"fps": fps, "forward_axis": config.get("forward_axis", "+Y")},
        "thresholds": config.get("thresholds", {}),
        "crafts": [],
        "ordnance": [],
        "clearances": [],
        "zerog_vfx": [],
        "symmetry_checks": [],
        "thruster_allocations": list(config.get("thruster_allocations", [])),
        "evasion_checks": list(config.get("evasion_checks", [])),
        "muzzle_clips": list(config.get("muzzle_clips", [])),
        "impact_events": list(config.get("impact_events", [])),
    }
    if "opening_state" in config:
        telemetry["opening_state"] = config["opening_state"]

    craft_cfgs = config.get("crafts", [])
    craft_frames: Dict[str, List[Dict[str, Any]]] = {c["name"]: [] for c in craft_cfgs}

    clearance_cfgs = config.get("clearance_pairs", [])
    sampled_frames = list(range(frame_start, frame_end + 1, step))

    for fnum in sampled_frames:
        scene.frame_set(fnum)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        for ccfg in craft_cfgs:
            cname = ccfg["name"]
            obj = bpy.data.objects.get(cname)
            if obj is None:
                raise KeyError(f"Craft object '{cname}' not found in {blend_path}.")
            eo = obj.evaluated_get(depsgraph)
            mw = eo.matrix_world
            q = mw.to_quaternion()
            entry: Dict[str, Any] = {
                "frame": fnum,
                "pos": [mw.translation.x, mw.translation.y, mw.translation.z],
                "quat_wxyz": [q.w, q.x, q.y, q.z],
            }
            t_prop = ccfg.get("throttle_prop")
            if t_prop and t_prop in eo:
                entry["throttle"] = float(eo[t_prop])
            r_prop = ccfg.get("retro_prop")
            if r_prop and r_prop in eo:
                entry["retro_active"] = bool(eo[r_prop])
            u_props = ccfg.get("thruster_props")
            if isinstance(u_props, dict):
                entry["thruster_u"] = {
                    t_name: float(eo[p_name])
                    for t_name, p_name in u_props.items()
                    if p_name in eo
                }
            craft_frames[cname].append(entry)

        for mcfg in config.get("muzzle_clip_objects", []):
            f0, f1 = mcfg.get("frame_range", [frame_start, frame_end])
            if not (int(f0) <= fnum <= int(f1)):
                continue
            m_obj = bpy.data.objects.get(mcfg["object"])
            c_obj = bpy.data.objects.get(mcfg["craft"])
            if m_obj is None or c_obj is None:
                raise KeyError(f"Muzzle clip objects '{mcfg['object']}', '{mcfg['craft']}' not found.")
            eo_m = m_obj.evaluated_get(depsgraph)
            if eo_m.hide_render:
                continue
            inv_c = c_obj.evaluated_get(depsgraph).matrix_world.inverted()
            xform = inv_c @ eo_m.matrix_world
            me_m = eo_m.to_mesh()
            if len(me_m.vertices) > 0:
                min_y = min((xform @ v.co).y for v in me_m.vertices)
                telemetry["muzzle_clips"].append({
                    "name": mcfg["object"],
                    "frame": fnum,
                    "min_local_y": float(min_y),
                    "min_safe_local_y": float(mcfg.get("min_safe_local_y", 0.0)),
                })
            eo_m.to_mesh_clear()

        for pcfg in clearance_cfgs:
            watch_frames = pcfg.get("frames")
            if watch_frames and fnum not in watch_frames:
                continue
            oa = bpy.data.objects.get(pcfg["a"])
            ob = bpy.data.objects.get(pcfg["b"])
            if oa is None or ob is None:
                raise KeyError(f"Clearance objects '{pcfg['a']}', '{pcfg['b']}' not found.")
            bvh_a = _world_bvh_from_object(oa, depsgraph)
            bvh_b = _world_bvh_from_object(ob, depsgraph)
            overlaps = bvh_a.overlap(bvh_b)
            min_dist = 0.0 if overlaps else float("inf")
            if not overlaps:
                for src, dst in ((oa, bvh_b), (ob, bvh_a)):
                    bm = bmesh.new()
                    eo = src.evaluated_get(depsgraph)
                    me = eo.to_mesh()
                    bm.from_mesh(me)
                    eo.to_mesh_clear()
                    bm.transform(src.matrix_world)
                    for v in bm.verts:
                        _, _, _, d = dst.find_nearest(v.co)
                        if d < min_dist:
                            min_dist = d
                    bm.free()
            if math.isinf(min_dist):
                min_dist = 9999.0
            telemetry["clearances"].append({
                "pair": [pcfg["a"], pcfg["b"]],
                "frame": fnum,
                "min_distance_m": 0.0 if overlaps else min_dist,
                "required_clearance_m": float(pcfg.get("required_m", DEFAULT_THRESHOLDS["min_clearance_m"])),
                "overlap": bool(overlaps),
            })

    for ccfg in craft_cfgs:
        c_entry = {
            "name": ccfg["name"],
            "class": ccfg.get("class", "fighter"),
            "forward_axis": ccfg.get("forward_axis", config.get("forward_axis", "+Y")),
            "max_g": ccfg.get("max_g"),
            "frames": craft_frames[ccfg["name"]],
        }
        if "mass_kg" in ccfg:
            c_entry["mass_kg"] = ccfg["mass_kg"]
        if "inertia_kgm2" in ccfg:
            c_entry["inertia_kgm2"] = ccfg["inertia_kgm2"]
        if "thrusters" in ccfg:
            c_entry["thrusters"] = ccfg["thrusters"]
        telemetry["crafts"].append(c_entry)

    # Ordnance extraction & target ray_cast verification against target mesh
    for ocfg in config.get("ordnance", []):
        o_entry = dict(ocfg)
        l_frame = ocfg.get("launch_frame")
        if ocfg.get("muzzle_object") and l_frame is not None:
            scene.frame_set(int(l_frame))
            dg = bpy.context.evaluated_depsgraph_get()
            m_obj = bpy.data.objects.get(ocfg["muzzle_object"])
            if m_obj is None:
                raise KeyError(f"Muzzle object '{ocfg['muzzle_object']}' not found.")
            m_pos = m_obj.evaluated_get(dg).matrix_world.translation
            o_entry.setdefault("muzzle_world_at_launch", [m_pos.x, m_pos.y, m_pos.z])
            o_entry.setdefault("launch_origin", [m_pos.x, m_pos.y, m_pos.z])
        if ocfg.get("projectile_object") and ocfg.get("frame_range"):
            p_obj = bpy.data.objects.get(ocfg["projectile_object"])
            if p_obj is None:
                raise KeyError(f"Projectile object '{ocfg['projectile_object']}' not found.")
            f0, f1 = int(ocfg["frame_range"][0]), int(ocfg["frame_range"][1])
            traj = []
            for pf in range(f0, f1 + 1):
                scene.frame_set(pf)
                dg = bpy.context.evaluated_depsgraph_get()
                mw = p_obj.evaluated_get(dg).matrix_world
                q = mw.to_quaternion()
                traj.append({
                    "frame": pf,
                    "pos": [mw.translation.x, mw.translation.y, mw.translation.z],
                    "quat_wxyz": [q.w, q.x, q.y, q.z],
                })
            o_entry["trajectory"] = traj
            o_entry.setdefault("launch_frame", f0)
        target_name = ocfg.get("target_object")
        launch_orig = o_entry.get("launch_origin") or o_entry.get("muzzle_world_at_launch")
        if target_name and "target_hit_pos" in o_entry and launch_orig is not None:
            tobj = bpy.data.objects.get(target_name)
            if tobj is None:
                raise KeyError(f"Target object '{target_name}' not found.")
            hit_frame = int(o_entry.get("impact_frame", frame_end))
            scene.frame_set(hit_frame)
            depsgraph = bpy.context.evaluated_depsgraph_get()
            bvh_t = _world_bvh_from_object(tobj, depsgraph)
            orig = Vector(launch_orig)
            tgt = Vector(o_entry["target_hit_pos"])
            diff = tgt - orig
            if diff.length < 1e-6:
                o_entry["impact_surface_error_m"] = 999.0
            else:
                loc, norm, _, _ = bvh_t.ray_cast(orig, diff.normalized())
                if loc is None:
                    o_entry["impact_surface_error_m"] = 999.0
                else:
                    o_entry["impact_surface_error_m"] = float((tgt - loc).length)
                    o_entry["target_surface_normal"] = [norm.x, norm.y, norm.z]
        telemetry["ordnance"].append(o_entry)

    # Symmetry checks (-X mirrored onto +X)
    scene.frame_set(int(config.get("symmetry_frame", frame_start)))
    depsgraph = bpy.context.evaluated_depsgraph_get()
    for scfg in config.get("symmetry_objects", []):
        obj = bpy.data.objects.get(scfg["name"])
        if obj is None:
            raise KeyError(f"Symmetry object '{scfg['name']}' not found.")
        bm = bmesh.new()
        eo = obj.evaluated_get(depsgraph)
        me = eo.to_mesh()
        bm.from_mesh(me)
        eo.to_mesh_clear()
        y_min = scfg.get("y_min", -1e9)
        y_max = scfg.get("y_max", 1e9)
        z_min = scfg.get("z_min", -1e9)
        z_max = scfg.get("z_max", 1e9)

        # Bidirectional symmetry check: -X mirrored onto +X and +X against -X
        bm_neg = bm.copy()
        del_pos = [f for f in bm_neg.faces if f.calc_center_median().x > 0.0]
        if del_pos:
            bmesh.ops.delete(bm_neg, geom=del_pos, context="FACES")
        for v in bm_neg.verts:
            v.co.x = -v.co.x
        bvh_neg_mirrored = BVHTree.FromBMesh(bm_neg)

        bm_pos = bm.copy()
        del_neg = [f for f in bm_pos.faces if f.calc_center_median().x < 0.0]
        if del_neg:
            bmesh.ops.delete(bm_pos, geom=del_neg, context="FACES")
        bvh_pos = BVHTree.FromBMesh(bm_pos)

        max_gap = 0.0
        sample_pts = [v.co for v in bm.verts] + [f.calc_center_median() for f in bm.faces]
        for pt in sample_pts:
            if not (y_min <= pt.y <= y_max and z_min <= pt.z <= z_max):
                continue
            if pt.x > 0.05:
                _, _, _, d = bvh_neg_mirrored.find_nearest(pt)
                if d is not None and d > max_gap:
                    max_gap = d
            elif pt.x < -0.05:
                mirrored = Vector((-pt.x, pt.y, pt.z))
                _, _, _, d = bvh_pos.find_nearest(mirrored)
                if d is not None and d > max_gap:
                    max_gap = d
        bm.free()
        bm_neg.free()
        bm_pos.free()
        telemetry["symmetry_checks"].append({
            "name": scfg["name"],
            "max_gap_m": max_gap,
            "tolerance_m": float(scfg.get("tolerance_m", DEFAULT_THRESHOLDS["symmetry_max_gap_m"])),
        })

    # Zero-G fluid domains
    grav_scale = 1.0 if (scene.use_gravity and any(abs(x) > 1e-6 for x in scene.gravity)) else 0.0
    for dname in config.get("fluid_domains", []):
        obj = bpy.data.objects.get(dname)
        if obj is None:
            raise KeyError(f"Fluid domain '{dname}' not found.")
        for mod in obj.modifiers:
            if mod.type == "FLUID" and mod.fluid_type == "DOMAIN":
                ds = mod.domain_settings
                telemetry["zerog_vfx"].append({
                    "name": dname,
                    "gravity_weight": float(ds.effector_weights.gravity) * grav_scale,
                    "buoyancy_density": float(ds.alpha),
                    "buoyancy_heat": float(ds.beta),
                })

    return telemetry


def _parse_cli_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]
    parser = argparse.ArgumentParser(description="Hard Sci-Fi Physics & Ballistics Auditor")
    parser.add_argument("--input", type=Path, help="Canonical physics telemetry JSON file")
    parser.add_argument("--blend", type=Path, help="Blender .blend scene file")
    parser.add_argument("--config", type=Path, help="Scene audit config JSON for --blend mode")
    parser.add_argument("--json-out", type=Path, help="Optional output JSON report path")
    parser.add_argument("--blender-exe", type=Path, default=DEFAULT_BLENDER_EXE, help="Path to blender.exe")
    return parser.parse_args(argv)


def main() -> int:
    args = _parse_cli_args()
    if args.input and args.blend:
        raise SystemExit("Pass either --input or --blend, not both.")
    if not args.input and not args.blend:
        raise SystemExit("Provide --input <telemetry.json> or --blend <scene.blend>.")

    if args.blend:
        try:
            import bpy  # noqa: F401
            in_blender = True
        except ImportError:
            in_blender = False

        if not in_blender:
            cmd = [
                str(args.blender_exe),
                "--background",
                "--factory-startup",
                "--disable-autoexec",
                "--python-exit-code",
                "1",
                "--python",
                str(Path(__file__).resolve()),
                "--",
                "--blend",
                str(args.blend.resolve()),
            ]
            if args.config:
                cmd.extend(["--config", str(args.config.resolve())])
            if args.json_out:
                cmd.extend(["--json-out", str(args.json_out.resolve())])
            proc = subprocess.run(cmd)
            return proc.returncode

        cfg = json.loads(args.config.read_text(encoding="utf-8")) if args.config else {}
        data = extract_telemetry_from_blender(args.blend.resolve(), cfg)
    else:
        data = json.loads(args.input.read_text(encoding="utf-8"))

    report = run_audit(data)
    text = json.dumps(report, ensure_ascii=False, indent=2)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
