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


def _is_finite_num(val: Any) -> bool:
    if isinstance(val, bool) or val is None:
        return False
    try:
        return math.isfinite(float(val))
    except (TypeError, ValueError):
        return False


def _parse_finite_vec(val: Any, expected_len: int = 3) -> Optional[Tuple[float, ...]]:
    if not isinstance(val, (list, tuple)) or len(val) != expected_len:
        return None
    out: List[float] = []
    for c in val:
        if not _is_finite_num(c):
            return None
        out.append(float(c))
    return tuple(out)


def _resolve_sample_times(frames: List[Dict[str, Any]], fps: float) -> Tuple[Optional[List[float]], Optional[str]]:
    """Resolve strictly increasing finite physical timestamps from time_s (preferred) or frame/fps."""
    if not _is_finite_num(fps) or float(fps) <= 0.0:
        return None, f"Invalid fps={fps}; fps must be finite and > 0."
    fps_f = float(fps)
    has_t = [f.get("time_s") is not None for f in frames]
    if any(has_t):
        if not all(has_t):
            return None, "Partial time_s specification across frames; provide time_s on every frame or omit it completely."
        times: List[float] = []
        for idx, f in enumerate(frames):
            tv = f.get("time_s")
            if not _is_finite_num(tv):
                return None, f"Non-finite time_s={tv!r} at sample index {idx}."
            times.append(float(tv))
        for i in range(len(times) - 1):
            if times[i + 1] - times[i] <= 1e-9:
                return None, f"time_s must be strictly increasing (sample {i}: {times[i]} -> {times[i + 1]})."
        return times, None

    fnums: List[float] = []
    for idx, f in enumerate(frames):
        fv = f.get("frame")
        if not _is_finite_num(fv):
            return None, f"Missing or non-finite frame index at sample {idx}."
        fnums.append(float(fv))
    for i in range(len(fnums) - 1):
        if fnums[i + 1] <= fnums[i]:
            return None, f"Frame indices must be strictly increasing ({fnums[i]} -> {fnums[i + 1]})."
    return [fn / fps_f for fn in fnums], None


def _segment_segment_distance(
    p1: Tuple[float, float, float],
    q1: Tuple[float, float, float],
    p2: Tuple[float, float, float],
    q2: Tuple[float, float, float],
) -> float:
    """Exact minimum Euclidean distance between closed 3D line segments [p1,q1] and [p2,q2]."""
    d1 = v_sub(q1, p1)
    d2 = v_sub(q2, p2)
    r = v_sub(p1, p2)
    a = v_dot(d1, d1)
    e = v_dot(d2, d2)
    f = v_dot(d2, r)
    eps = 1e-12
    if a <= eps and e <= eps:
        return v_norm(r)
    if a <= eps:
        s = 0.0
        t = max(0.0, min(1.0, f / e))
    else:
        c = v_dot(d1, r)
        if e <= eps:
            t = 0.0
            s = max(0.0, min(1.0, -c / a))
        else:
            b = v_dot(d1, d2)
            denom = a * e - b * b
            if denom > eps:
                s = max(0.0, min(1.0, (b * f - c * e) / denom))
            else:
                s = 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t = 0.0
                s = max(0.0, min(1.0, -c / a))
            elif t > 1.0:
                t = 1.0
                s = max(0.0, min(1.0, (b - c) / a))
    c1 = v_add(p1, v_scale(d1, s))
    c2 = v_add(p2, v_scale(d2, t))
    return v_norm(v_sub(c1, c2))


def compute_kinematics(
    frames: List[Dict[str, Any]],
    fps: float,
    times: Optional[List[float]] = None,
    *,
    ignore_provided: bool = False,
) -> Tuple[List[Tuple[float, float, float]], List[Tuple[float, float, float]]]:
    """Compute per-frame velocity and acceleration via exact non-uniform 2nd-order finite differences."""
    n = len(frames)
    if times is None:
        resolved, err = _resolve_sample_times(frames, fps)
        if err is not None or resolved is None:
            raise ValueError(err or "Invalid sample timestamps.")
        times = resolved
    positions = [tuple(float(c) for c in f["pos"]) for f in frames]

    velocities: List[Tuple[float, float, float]] = []
    for i in range(n):
        if (not ignore_provided) and "vel" in frames[i] and frames[i]["vel"] is not None:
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
            dt0 = times[i] - times[i - 1]
            dt1 = times[i + 1] - times[i]
            v_prev = v_scale(v_sub(positions[i], positions[i - 1]), 1.0 / dt0)
            v_next = v_scale(v_sub(positions[i + 1], positions[i]), 1.0 / dt1)
            velocities.append(v_scale(v_add(v_scale(v_prev, dt1), v_scale(v_next, dt0)), 1.0 / (dt0 + dt1)))

    accels: List[Tuple[float, float, float]] = []
    for i in range(n):
        if (not ignore_provided) and "acc" in frames[i] and frames[i]["acc"] is not None:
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
        missing_cprops = craft.get("missing_craft_props")
        if missing_cprops:
            add_violation(
                violations,
                "MISSING_CRAFT_PROPERTY",
                name,
                f"Craft '{name}' is missing configured Blender custom property(ies): {sorted(missing_cprops)}.",
                details={"missing_craft_props": sorted(missing_cprops)},
            )
        if len(frames) < 3:
            add_violation(
                violations,
                "INVALID_FRAME_ORDER",
                name,
                f"Craft '{name}' needs at least 3 trajectory samples, got {len(frames)}.",
            )
            continue

        frame_nums: List[int] = []
        non_finite_err: Optional[Tuple[Optional[int], str]] = None
        for idx_f, sample in enumerate(frames):
            raw_fn = sample.get("frame")
            if not _is_finite_num(raw_fn):
                non_finite_err = (None, f"invalid/non-finite frame index at sample {idx_f}")
                break
            fnum_i = int(raw_fn)
            frame_nums.append(fnum_i)
            if _parse_finite_vec(sample.get("pos"), 3) is None:
                non_finite_err = (fnum_i, f"non-finite or invalid pos={sample.get('pos')!r}")
                break
            if sample.get("vel") is not None and _parse_finite_vec(sample.get("vel"), 3) is None:
                non_finite_err = (fnum_i, f"non-finite or invalid vel={sample.get('vel')!r}")
                break
            if sample.get("acc") is not None and _parse_finite_vec(sample.get("acc"), 3) is None:
                non_finite_err = (fnum_i, f"non-finite or invalid acc={sample.get('acc')!r}")
                break
            if sample.get("quat_wxyz") is not None and _parse_finite_vec(sample.get("quat_wxyz"), 4) is None:
                non_finite_err = (fnum_i, f"non-finite or invalid quat_wxyz={sample.get('quat_wxyz')!r}")
                break
            if sample.get("forward") is not None and _parse_finite_vec(sample.get("forward"), 3) is None:
                non_finite_err = (fnum_i, f"non-finite or invalid forward={sample.get('forward')!r}")
                break
            if sample.get("throttle") is not None and not _is_finite_num(sample.get("throttle")):
                non_finite_err = (fnum_i, f"non-finite throttle={sample.get('throttle')!r}")
                break

        if non_finite_err is not None:
            add_violation(
                violations,
                "NON_FINITE_TELEMETRY",
                name,
                f"Craft '{name}' contains non-finite telemetry: {non_finite_err[1]}.",
                frame=non_finite_err[0],
            )
            continue

        if any(frame_nums[i] >= frame_nums[i + 1] for i in range(len(frame_nums) - 1)):
            add_violation(
                violations,
                "INVALID_FRAME_ORDER",
                name,
                f"Craft '{name}' frames must be strictly increasing.",
            )
            continue

        times, t_err = _resolve_sample_times(frames, fps)
        if t_err is not None or times is None:
            add_violation(
                violations,
                "INVALID_TIMEBASE",
                name,
                f"Craft '{name}' timebase error: {t_err}",
            )
            continue

        kin_source = str(craft.get("kinematics_source", "positions")).lower()
        vel_pos, acc_pos = compute_kinematics(frames, fps, times=times, ignore_provided=True)
        if kin_source == "measured" or bool(craft.get("trust_provided_kinematics", False)):
            velocities, accels = compute_kinematics(frames, fps, times=times, ignore_provided=False)
        else:
            # Verify any externally provided vel/acc agrees with position trajectory; use position-derived kinematics authoritatively.
            bad_kin_msgs: List[Tuple[int, str]] = []
            for idx_k, sample in enumerate(frames):
                is_interior = (0 < idx_k < len(frames) - 1)
                if sample.get("vel") is not None and is_interior:
                    v_prov = tuple(float(c) for c in sample["vel"])
                    dv = v_norm(v_sub(v_prov, vel_pos[idx_k]))
                    tol_v = max(2.0, 0.25 * v_norm(vel_pos[idx_k]))
                    if dv > tol_v:
                        bad_kin_msgs.append((frame_nums[idx_k], f"vel mismatch {dv:.2f} m/s (provided={v_norm(v_prov):.2f}, pos_derived={v_norm(vel_pos[idx_k]):.2f})"))
                if sample.get("acc") is not None and is_interior:
                    a_prov = tuple(float(c) for c in sample["acc"])
                    da = v_norm(v_sub(a_prov, acc_pos[idx_k]))
                    tol_a = max(2.0, 0.25 * v_norm(acc_pos[idx_k]))
                    if da > tol_a:
                        bad_kin_msgs.append((frame_nums[idx_k], f"acc mismatch {da:.2f} m/s^2 (provided={v_norm(a_prov):.2f}, pos_derived={v_norm(acc_pos[idx_k]):.2f})"))
            if bad_kin_msgs:
                add_violation(
                    violations,
                    "KINEMATICS_CONSISTENCY_VIOLATION",
                    name,
                    f"Craft '{name}' supplied vel/acc contradicts position trajectory at F{bad_kin_msgs[0][0]} ({bad_kin_msgs[0][1]}; {len(bad_kin_msgs)} mismatch(es)).",
                    frame=bad_kin_msgs[0][0],
                    details={"mismatch_count": len(bad_kin_msgs), "first_mismatch": bad_kin_msgs[0][1]},
                )
            velocities, accels = vel_pos, acc_pos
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
                dt = times[i] - times[i - 1]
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
                "time_s": times[i],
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
    skipped = 0

    for idx_ord, item in enumerate(items):
        oid = str(item.get("id", f"ordnance_{idx_ord + 1}"))
        has_verifiable = bool(
            item.get("trajectory")
            or item.get("muzzle_world_at_launch") is not None
            or item.get("target_hit_pos") is not None
            or item.get("impact_surface_error_m") is not None
            or item.get("target_surface_nearest") is not None
            or item.get("target_surface_normal") is not None
            or item.get("explosion_triggered") is not None
            or item.get("impact_frame") is not None
            or item.get("fx_first_frame") is not None
            or item.get("fx_frames")
        )
        if not has_verifiable:
            skipped += 1
            add_violation(
                violations,
                "EMPTY_ORDNANCE_RECORD",
                oid,
                f"Ordnance entry '{oid}' contains no verifiable trajectory, launch, impact, or FX fields.",
            )
            continue
        checked += 1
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
            bad_pos = any(_parse_finite_vec(p.get("pos"), 3) is None for p in traj)
            if bad_pos:
                add_violation(
                    violations,
                    "NON_FINITE_TELEMETRY",
                    oid,
                    f"Ordnance '{oid}' trajectory contains non-finite position values.",
                )
            else:
                t_times, t_err = _resolve_sample_times(traj, fps)
                if t_err is not None or t_times is None:
                    add_violation(
                        violations,
                        "INVALID_FRAME_ORDER",
                        oid,
                        f"Ordnance '{oid}' trajectory timestamps invalid: {t_err}",
                    )
                else:
                    t_frames = [int(p.get("frame", idx_f + 1)) for idx_f, p in enumerate(traj)]
                    vels, _ = compute_kinematics(traj, fps, times=t_times)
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
        "ordnance_requested": len(items),
        "ordnance_checked": checked,
        "ordnance_skipped": skipped,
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
    clearances_executed = 0
    clearances_skipped = 0
    min_clearance_seen: Optional[float] = None
    for item in clearances:
        pair = item.get("pair", ["A", "B"])
        label = f"{pair[0]}<->{pair[1]}"
        if bool(item.get("empty_frame_scope", False)):
            clearances_skipped += 1
            add_violation(
                violations,
                "EMPTY_CLEARANCE_SCOPE",
                label,
                f"Clearance pair '{label}' evaluated 0 frames (explicit frame filter did not match any audited frame).",
            )
            continue
        raw_dist = item.get("min_distance_m")
        raw_req = item.get("required_clearance_m", thr["min_clearance_m"])
        if not _is_finite_num(raw_dist) or not _is_finite_num(raw_req):
            clearances_skipped += 1
            add_violation(
                violations,
                "NON_FINITE_TELEMETRY",
                label,
                f"Clearance record for '{label}' contains non-finite values (min_distance_m={raw_dist!r}, required={raw_req!r}).",
                frame=item.get("frame"),
            )
            continue
        clearances_executed += 1
        dist = float(raw_dist)
        req = float(raw_req)
        contained = bool(item.get("contained", False))
        overlap = bool(item.get("overlap", False)) or contained
        min_clearance_seen = dist if min_clearance_seen is None else min(min_clearance_seen, dist)
        if dist < req or overlap:
            add_violation(
                violations,
                "CLEARANCE_PENETRATION",
                label,
                (
                    f"Pair '{label}' clearance {dist:.3f} m violated required {req:.3f} m "
                    f"(overlap={bool(item.get('overlap', False))}, contained={contained})."
                ),
                frame=item.get("frame"),
                details={"min_distance_m": round(dist, 4), "required_m": req, "contained": contained},
            )

    zerog_items = data.get("zerog_vfx", [])
    zerog_executed = 0
    zerog_skipped = 0
    for idx_z, dom in enumerate(zerog_items):
        dname = str(dom.get("name", f"vdb_domain_{idx_z + 1}"))
        if bool(dom.get("missing_fluid_domain_modifier", False)):
            zerog_skipped += 1
            add_violation(
                violations,
                "MISSING_FLUID_DOMAIN_MODIFIER",
                dname,
                f"Configured fluid domain '{dname}' has no Blender FLUID DOMAIN modifier.",
            )
            continue
        missing_zkeys = [k for k in ("gravity_weight", "buoyancy_density", "buoyancy_heat") if dom.get(k) is None]
        if missing_zkeys:
            zerog_skipped += 1
            add_violation(
                violations,
                "INCOMPLETE_ZEROG_RECORD",
                dname,
                f"Zero-G domain '{dname}' is missing required parameter(s): {missing_zkeys}.",
                details={"missing_fields": missing_zkeys},
            )
            continue
        raw_g = dom["gravity_weight"]
        raw_bd = dom["buoyancy_density"]
        raw_bh = dom["buoyancy_heat"]
        if not (_is_finite_num(raw_g) and _is_finite_num(raw_bd) and _is_finite_num(raw_bh)):
            zerog_skipped += 1
            add_violation(
                violations,
                "NON_FINITE_TELEMETRY",
                dname,
                f"Zero-G domain '{dname}' contains non-finite fluid parameters.",
            )
            continue
        zerog_executed += 1
        g_w = float(raw_g)
        b_d = float(raw_bd)
        b_h = float(raw_bh)
        if abs(g_w) > 1e-6 or abs(b_d) > 1e-6 or abs(b_h) > 1e-6:
            add_violation(
                violations,
                "ZEROG_PARAMETER_VIOLATION",
                dname,
                f"Zero-G domain '{dname}' has non-zero gravity/buoyancy (gravity={g_w}, density={b_d}, heat={b_h}).",
                details={"gravity_weight": g_w, "buoyancy_density": b_d, "buoyancy_heat": b_h},
            )

    sym_items = data.get("symmetry_checks", [])
    sym_executed = 0
    sym_skipped = 0
    for idx_s, sym in enumerate(sym_items):
        sname = str(sym.get("name", f"hull_{idx_s + 1}"))
        raw_tol = sym.get("tolerance_m", thr["symmetry_max_gap_m"])
        if not _is_finite_num(raw_tol):
            sym_skipped += 1
            add_violation(violations, "NON_FINITE_TELEMETRY", sname, f"Symmetry check '{sname}' has non-finite tolerance_m={raw_tol!r}.")
            continue
        tol = float(raw_tol)
        unmatched = int(sym.get("unmatched_points", 0))
        sample_cnt = sym.get("sample_count")
        if unmatched > 0 or sample_cnt == 0 or sym.get("max_gap_m") is None:
            sym_skipped += 1
            add_violation(
                violations,
                "ASYMMETRIC_HULL_GAP",
                sname,
                (
                    f"Hull '{sname}' symmetry sampling failed or is one-sided "
                    f"(sample_count={sample_cnt}, unmatched_points={unmatched}, "
                    f"has_pos_faces={sym.get('has_pos_faces')}, has_neg_faces={sym.get('has_neg_faces')})."
                ),
                details={
                    "sample_count": sample_cnt,
                    "unmatched_points": unmatched,
                    "has_pos_faces": sym.get("has_pos_faces"),
                    "has_neg_faces": sym.get("has_neg_faces"),
                },
            )
            continue
        if not _is_finite_num(sym["max_gap_m"]):
            sym_skipped += 1
            add_violation(violations, "NON_FINITE_TELEMETRY", sname, f"Symmetry check '{sname}' has non-finite max_gap_m.")
            continue
        sym_executed += 1
        max_gap = float(sym["max_gap_m"])
        if max_gap > tol:
            add_violation(
                violations,
                "ASYMMETRIC_HULL_GAP",
                sname,
                f"Hull '{sname}' mirror gap {max_gap:.3f} m exceeds symmetry tolerance {tol:.3f} m.",
                details={"max_gap_m": round(max_gap, 4), "tolerance_m": tol},
            )

    opening = data.get("opening_state")
    opening_checked = 0
    if isinstance(opening, dict):
        opening_checked = 1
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
        "clearance_pairs_requested": len(clearances),
        "clearance_pairs_checked": clearances_executed,
        "clearance_pairs_skipped": clearances_skipped,
        "min_clearance_seen_m": round(min_clearance_seen, 4) if min_clearance_seen is not None else None,
        "zerog_domains_requested": len(zerog_items),
        "zerog_domains_checked": zerog_executed,
        "zerog_domains_skipped": zerog_skipped,
        "symmetry_requested": len(sym_items),
        "symmetry_checked": sym_executed,
        "symmetry_skipped": sym_skipped,
        "opening_state_checked": opening_checked,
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
            if craft.get("missing_thruster_props") and "missing_thruster_props" not in item:
                item["missing_thruster_props"] = craft["missing_thruster_props"]
            alloc_items.append(item)
        elif (
            craft.get("thrusters")
            or craft.get("missing_thruster_props")
            or any("thruster_u" in f or "u" in f for f in craft.get("frames", []))
        ):
            alloc_items.append({
                "craft": craft.get("name", "unnamed_craft"),
                "mass_kg": craft.get("mass_kg"),
                "inertia_kgm2": craft.get("inertia_kgm2"),
                "thrusters": craft.get("thrusters"),
                "missing_thruster_props": craft.get("missing_thruster_props"),
                "frames": craft.get("frames", []),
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
    valid_items_checked = 0

    for item in alloc_items:
        cname = str(item.get("craft", "unnamed_craft"))
        frames = item.get("frames", [])
        missing_props = item.get("missing_thruster_props")
        if missing_props:
            add_violation(
                violations,
                "MISSING_THRUSTER_CHANNELS",
                cname,
                f"Craft '{cname}' is missing configured Blender thruster custom property(ies): {missing_props}.",
                details={"missing_thruster_props": missing_props},
            )
        if not frames:
            add_violation(
                violations,
                "MISSING_THRUSTER_COMMANDS",
                cname,
                f"Thruster allocation item for '{cname}' has 0 frames.",
            )
            continue

        specs = None
        if item.get("thrusters") is not None:
            try:
                specs = ts.parse_thrusters(item["thrusters"])
            except (ValueError, TypeError, KeyError) as exc:
                add_violation(
                    violations,
                    "INVALID_THRUSTER_SPEC",
                    cname,
                    f"Craft '{cname}' has invalid thruster specification: {exc}",
                )
                continue
            if not specs:
                add_violation(
                    violations,
                    "INVALID_THRUSTER_SPEC",
                    cname,
                    f"Craft '{cname}' thruster list is empty.",
                )
                continue

        kin_override = None
        inertia_mat = None
        mass_kg = 0.0
        if (
            specs is not None
            and item.get("mass_kg") is not None
            and item.get("inertia_kgm2") is not None
            and len(frames) >= 3
            and all("pos" in f and "quat_wxyz" in f for f in frames)
        ):
            times, t_err = _resolve_sample_times(frames, fps)
            if t_err is not None or times is None:
                add_violation(
                    violations,
                    "INVALID_TIMEBASE",
                    cname,
                    f"Craft '{cname}' thruster allocation timebase error: {t_err}",
                )
                continue
            bad_kin_frame: Optional[int] = None
            for idx_k, fr_k in enumerate(frames):
                if _parse_finite_vec(fr_k.get("pos"), 3) is None or _parse_finite_vec(fr_k.get("quat_wxyz"), 4) is None:
                    bad_kin_frame = int(fr_k.get("frame", idx_k + 1)) if _is_finite_num(fr_k.get("frame", idx_k + 1)) else None
                    break
            if bad_kin_frame is not None or not _is_finite_num(item.get("mass_kg")) or float(item["mass_kg"]) <= 0.0:
                add_violation(
                    violations,
                    "NON_FINITE_TELEMETRY",
                    cname,
                    f"Craft '{cname}' has non-finite kinematics or invalid mass_kg in thruster allocation.",
                    frame=bad_kin_frame,
                )
                continue
            try:
                inertia_mat = ts._normalize_inertia(item["inertia_kgm2"])
                if not all(all(math.isfinite(c) for c in row) for row in inertia_mat):
                    raise ValueError("Non-finite inertia tensor")
                kin_override = ts.compute_body_kinematics(
                    [f["pos"] for f in frames],
                    [f["quat_wxyz"] for f in frames],
                    times,
                )
            except (ValueError, TypeError) as exc:
                add_violation(
                    violations,
                    "NON_FINITE_TELEMETRY",
                    cname,
                    f"Craft '{cname}' failed inverse dynamics computation: {exc}",
                )
                continue
            mass_kg = float(item["mass_kg"])

        valid_items_checked += 1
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
        oob_u_records: List[Tuple[int, str, float]] = []
        non_finite_u_frames: List[int] = []
        unknown_u_channels: set[str] = set()
        missing_cmd_frames: List[int] = []

        for idx, fr in enumerate(frames):
            fnum = int(fr.get("frame", idx + 1)) if _is_finite_num(fr.get("frame", idx + 1)) else idx + 1
            u_map = fr.get("thruster_u", fr.get("u"))

            if kin_override is not None and inertia_mat is not None:
                ab = kin_override["acc_body"][idx]
                wb = kin_override["omega_body"][idx]
                alp = kin_override["alpha_body"][idx]
                f_req = v_scale(ab, mass_kg)
                iw = ts._mat3_mul_vec(inertia_mat, wb)
                ialp = ts._mat3_mul_vec(inertia_mat, alp)
                tau_req = v_add(ialp, ts._v_cross(wb, iw))
            else:
                f_req_v = _parse_finite_vec(fr.get("force_req_n", (0.0, 0.0, 0.0)), 3)
                t_req_v = _parse_finite_vec(fr.get("torque_req_nm", (0.0, 0.0, 0.0)), 3)
                wb_v = _parse_finite_vec(fr.get("omega_body_rad_s", (0.0, 0.0, 0.0)), 3)
                alp_raw = fr.get("alpha_body_rad_s2", (0.0, fr.get("alpha_y_rad_s2", 0.0), 0.0))
                alp_v = _parse_finite_vec(alp_raw, 3)
                if f_req_v is None or t_req_v is None or wb_v is None or alp_v is None:
                    non_finite_u_frames.append(fnum)
                    continue
                f_req, tau_req, wb, alp = f_req_v, t_req_v, wb_v, alp_v

            # Validate every supplied thruster command is finite and within physical [0, 1]
            frame_u_finite = True
            if isinstance(u_map, dict):
                for tk_name, raw_u in u_map.items():
                    if not _is_finite_num(raw_u):
                        frame_u_finite = False
                        non_finite_u_frames.append(fnum)
                        break
                    uk_val = float(raw_u)
                    if uk_val < -1e-6 or uk_val > 1.0 + 1e-6:
                        oob_u_records.append((fnum, str(tk_name), uk_val))
                    if specs is not None and tk_name not in spec_by_name:
                        unknown_u_channels.add(str(tk_name))
            elif u_map is not None:
                frame_u_finite = False
                non_finite_u_frames.append(fnum)
            if not frame_u_finite:
                continue

            if specs is not None and isinstance(u_map, dict):
                if not u_map:
                    missing_cmd_frames.append(fnum)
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
                    if not _is_finite_num(fr["wrench_residual_rel"]):
                        non_finite_u_frames.append(fnum)
                        continue
                    w_rel = float(fr["wrench_residual_rel"])
                elif "force_alloc_n" in fr and "torque_alloc_nm" in fr:
                    f_alloc_v = _parse_finite_vec(fr["force_alloc_n"], 3)
                    t_alloc_v = _parse_finite_vec(fr["torque_alloc_nm"], 3)
                    if f_alloc_v is None or t_alloc_v is None:
                        non_finite_u_frames.append(fnum)
                        continue
                    w_rel = max(
                        v_norm(v_sub(f_alloc_v, f_req)) / max(v_norm(f_req), f_floor),
                        v_norm(v_sub(t_alloc_v, tau_req)) / max(v_norm(tau_req), t_floor),
                    )
                else:
                    missing_cmd_frames.append(fnum)
                    w_rel = 1.0
                if fr.get("rcs_trans_effective_arm_m") is not None:
                    if not _is_finite_num(fr["rcs_trans_effective_arm_m"]):
                        non_finite_u_frames.append(fnum)
                        continue
                    arm_m = float(fr["rcs_trans_effective_arm_m"])
                elif fr.get("ventral_parasitic_torque_nm") is not None and fr.get("ventral_force_n") is not None:
                    if not (_is_finite_num(fr["ventral_parasitic_torque_nm"]) and _is_finite_num(fr["ventral_force_n"])):
                        non_finite_u_frames.append(fnum)
                        continue
                    vf = float(fr["ventral_force_n"])
                    arm_m = abs(float(fr["ventral_parasitic_torque_nm"])) / vf if vf > 10.0 else 0.0
                else:
                    arm_m = 0.0

            if not (math.isfinite(w_rel) and math.isfinite(arm_m)):
                non_finite_u_frames.append(fnum)
                continue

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

        if non_finite_u_frames:
            add_violation(
                violations,
                "NON_FINITE_TELEMETRY",
                cname,
                f"Craft '{cname}' has non-finite thruster commands or wrench telemetry at F{non_finite_u_frames[0]} ({len(non_finite_u_frames)} frames).",
                frame=non_finite_u_frames[0],
            )
        if oob_u_records:
            worst_f, worst_tn, worst_u = max(oob_u_records, key=lambda x: abs(x[2] - 0.5))
            add_violation(
                violations,
                "THRUSTER_COMMAND_OUT_OF_BOUNDS",
                cname,
                f"Craft '{cname}' thruster '{worst_tn}' command u={worst_u:.4f} at F{worst_f} is outside physical bounds [0, 1] ({len(oob_u_records)} violation(s)).",
                frame=worst_f,
                details={"thruster": worst_tn, "u": round(worst_u, 6), "oob_count": len(oob_u_records)},
            )
        if unknown_u_channels:
            add_violation(
                violations,
                "UNKNOWN_THRUSTER_CHANNEL",
                cname,
                f"Craft '{cname}' thruster_u contains unknown channel(s) not declared in thrusters: {sorted(unknown_u_channels)}.",
                details={"unknown_channels": sorted(unknown_u_channels)},
            )
        if missing_cmd_frames:
            add_violation(
                violations,
                "MISSING_THRUSTER_COMMANDS",
                cname,
                f"Craft '{cname}' has empty/missing thruster commands or residual telemetry on {len(missing_cmd_frames)} frame(s) (first F{missing_cmd_frames[0]}).",
                frame=missing_cmd_frames[0],
                details={"missing_frame_count": len(missing_cmd_frames)},
            )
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
        "crafts_checked": valid_items_checked,
        "crafts_requested": len(alloc_items),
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
    executed_segments = 0
    skipped_segments = 0

    for chk in checks:
        cname = str(chk.get("craft", "unnamed_craft"))
        c_frames_map = craft_lookup.get(cname, {})
        craft_obj = next((c for c in data.get("crafts", []) if c.get("name") == cname), None)
        if craft_obj is None:
            skipped_segments += 1
            add_violation(
                violations,
                "UNRESOLVED_CRAFT_REFERENCE",
                cname,
                f"Threat-triggered evasion check references unknown craft '{cname}' (not present in crafts).",
            )
            continue
        fwd_axis = str(chk.get("forward_axis", craft_obj.get("forward_axis", default_fwd_axis)))
        raw_frames = craft_obj.get("frames", [])
        if not raw_frames:
            skipped_segments += 1
            add_violation(
                violations,
                "EMPTY_EVASION_SCOPE",
                cname,
                f"Threat-triggered evasion check for craft '{cname}' has 0 trajectory frames.",
            )
            continue

        fr_range = chk.get("frame_range")
        if fr_range and len(fr_range) == 2:
            f0, f1 = int(fr_range[0]), int(fr_range[1])
            eval_frames = [s for s in raw_frames if f0 <= int(s["frame"]) <= f1]
        else:
            eval_frames = list(raw_frames)
        if not eval_frames:
            skipped_segments += 1
            add_violation(
                violations,
                "EMPTY_EVASION_SCOPE",
                cname,
                f"Threat-triggered evasion check for craft '{cname}' matched 0 frames in range {fr_range}.",
            )
            continue
        executed_segments += 1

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
                f_lo = int(eval_frames[i_lo]["frame"])
                f_hi = int(eval_frames[i_hi]["frame"])
                t_lo = c_frames_map.get(f_lo, {}).get("time_s")
                t_hi = c_frames_map.get(f_hi, {}).get("time_s")
                dt_b = (float(t_hi) - float(t_lo)) if (t_lo is not None and t_hi is not None) else ((f_hi - f_lo) / fps)
                if b_lo is not None and b_hi is not None and dt_b > 1e-9:
                    roll_rate_abs = abs((b_hi - b_lo) / dt_b)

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
        "segments_requested": len(checks),
        "segments_checked": executed_segments,
        "segments_skipped": skipped_segments,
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
    clips_skipped = 0
    for idx_c, clip in enumerate(clips):
        cname = str(clip.get("name", f"muzzle_clip_{idx_c + 1}"))
        fnum = clip.get("frame")
        has_stail = clip.get("s_tail") is not None
        has_local_y = clip.get("min_local_y") is not None
        if not has_stail and not has_local_y:
            clips_skipped += 1
            add_violation(
                violations,
                "INCOMPLETE_MUZZLE_CLIP",
                cname,
                f"Muzzle clip entry '{cname}' has neither 's_tail' nor 'min_local_y' measurement.",
                frame=fnum,
            )
            continue
        if (has_stail and not _is_finite_num(clip["s_tail"])) or (has_local_y and not _is_finite_num(clip["min_local_y"])):
            clips_skipped += 1
            add_violation(
                violations,
                "NON_FINITE_TELEMETRY",
                cname,
                f"Muzzle clip entry '{cname}' contains non-finite clipping measurement.",
                frame=fnum,
            )
            continue
        checked += 1
        if has_stail and float(clip["s_tail"]) < -1e-4:
            pen = -float(clip["s_tail"])
            worst_penetration = max(worst_penetration, pen)
            add_violation(
                violations,
                "MUZZLE_BACK_PENETRATION",
                cname,
                f"Muzzle clip '{cname}' s_tail={float(clip['s_tail']):.3f} m < 0 at F{fnum}.",
                frame=fnum,
            )
        if has_local_y:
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
        "items_requested": checked + clips_skipped,
        "items_checked": checked,
        "items_skipped": clips_skipped,
        "worst_penetration_m": round(worst_penetration, 4),
    }


def _inspect_fx_timing(
    item: Dict[str, Any],
    *,
    include_frame_key: bool = False,
) -> Tuple[Optional[int], List[str]]:
    """Inspect all FX timing fields, returning (earliest_visible_frame, conflict_messages)."""
    scalar_keys = ("fx_first_frame", "first_fx_frame", "explosion_frame", "breach_frame", "vfx_first_frame")
    if include_frame_key:
        scalar_keys = ("frame",) + scalar_keys

    seen: Dict[str, int] = {}
    for key in scalar_keys:
        if item.get(key) is not None:
            seen[key] = int(item[key])

    fx_list_min: Optional[int] = None
    if item.get("fx_frames"):
        fx_list_min = min(int(f) for f in item["fx_frames"])

    all_vals = list(seen.values())
    if fx_list_min is not None:
        all_vals.append(fx_list_min)
    if not all_vals:
        return None, []

    earliest = min(all_vals)
    conflicts: List[str] = []

    first_keys = [k for k in ("frame", "fx_first_frame", "first_fx_frame", "vfx_first_frame") if k in seen]
    if len(first_keys) >= 2:
        vals_set = {seen[k] for k in first_keys}
        if len(vals_set) > 1:
            detail = ", ".join(f"{k}={seen[k]}" for k in first_keys)
            conflicts.append(f"conflicting FX start fields ({detail})")

    if fx_list_min is not None:
        for k in first_keys:
            if seen[k] != fx_list_min:
                conflicts.append(f"{k}={seen[k]} conflicts with min(fx_frames)={fx_list_min}")
        for k in ("explosion_frame", "breach_frame"):
            if k in seen and fx_list_min < seen[k]:
                conflicts.append(f"min(fx_frames)={fx_list_min} precedes {k}={seen[k]}")

    return earliest, conflicts


def audit_impact_causality(
    data: Dict[str, Any],
    violations: List[Dict[str, Any]],
) -> Dict[str, Any]:
    checked = 0
    premature_count = 0
    unattributed_count = 0
    conflict_count = 0

    ord_items = data.get("ordnance", data.get("weapons", []))
    ord_by_id: Dict[str, Dict[str, Any]] = {}
    for idx_o, item in enumerate(ord_items):
        oid = str(item.get("id", f"ordnance_{idx_o + 1}"))
        ord_by_id[oid] = item
        imp_f = item.get("impact_frame")
        if imp_f is None and item.get("trajectory") and item.get("explosion_triggered") is True:
            imp_f = int(item["trajectory"][-1]["frame"])
        fx_f, fx_conflicts = _inspect_fx_timing(item, include_frame_key=False)
        for cmsg in fx_conflicts:
            conflict_count += 1
            add_violation(
                violations,
                "FX_TIMING_CONFLICT",
                oid,
                f"Ordnance '{oid}' has inconsistent FX timing metadata: {cmsg}.",
                frame=fx_f,
            )
        if imp_f is not None and fx_f is not None:
            checked += 1
            imp_i = int(imp_f)
            if fx_f < imp_i:
                premature_count += 1
                add_violation(
                    violations,
                    "PREMATURE_DETONATION",
                    oid,
                    f"Ordnance '{oid}' earliest FX activated at F{fx_f} before impact_frame F{imp_i} ({imp_i - fx_f} frame(s) early).",
                    frame=fx_f,
                    details={"fx_first_frame": fx_f, "impact_frame": imp_i, "lead_frames": imp_i - fx_f},
                )

    events = data.get("impact_events", data.get("vfx_events", []))
    skipped_events = 0
    for idx_e, ev in enumerate(events):
        if bool(ev.get("preexisting", False)):
            continue
        ename = str(ev.get("name", ev.get("id", f"impact_event_{idx_e + 1}")))
        if bool(ev.get("scene_object_never_visible", False)):
            skipped_events += 1
            add_violation(
                violations,
                "BOUND_VFX_NEVER_VISIBLE",
                ename,
                (
                    f"Impact VFX '{ename}' bound to Blender object '{ev.get('object')}' "
                    f"was hidden (hide_render=True) across all audited frames."
                ),
                details={"object": ev.get("object"), "impact_frame": ev.get("impact_frame")},
            )
            continue
        ev_f, ev_conflicts = _inspect_fx_timing(ev, include_frame_key=True)
        if ev_f is None:
            skipped_events += 1
            add_violation(
                violations,
                "INVALID_IMPACT_EVENT",
                ename,
                f"Impact VFX event '{ename}' has no valid frame / fx_first_frame / fx_frames.",
            )
            continue
        checked += 1
        for cmsg in ev_conflicts:
            conflict_count += 1
            add_violation(
                violations,
                "FX_TIMING_CONFLICT",
                ename,
                f"Impact VFX '{ename}' has inconsistent FX timing metadata: {cmsg}.",
                frame=ev_f,
            )

        pid = ev.get("projectile_id", ev.get("ordnance_id"))
        ev_imp = ev.get("impact_frame")
        imp_f: Optional[int] = None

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
            ord_imp = ord_item.get("impact_frame")
            if ord_imp is None and ord_item.get("trajectory"):
                ord_imp = int(ord_item["trajectory"][-1]["frame"])
            if ord_imp is not None and ev_imp is not None and int(ev_imp) != int(ord_imp):
                conflict_count += 1
                add_violation(
                    violations,
                    "IMPACT_FRAME_CONFLICT",
                    ename,
                    (
                        f"Impact VFX '{ename}' declares impact_frame=F{int(ev_imp)}, which conflicts "
                        f"with linked projectile '{pid}' impact_frame=F{int(ord_imp)}."
                    ),
                    frame=ev_f,
                    details={"event_impact_frame": int(ev_imp), "projectile_impact_frame": int(ord_imp), "projectile_id": str(pid)},
                )
            if ord_imp is not None:
                imp_f = int(ord_imp)
            elif ev_imp is not None:
                imp_f = int(ev_imp)
            else:
                unattributed_count += 1
                add_violation(
                    violations,
                    "UNATTRIBUTED_IMPACT_VFX",
                    ename,
                    f"Impact VFX '{ename}' at F{ev_f} links projectile '{pid}' which has no impact_frame or trajectory.",
                    frame=ev_f,
                )
                continue
        elif ev_imp is None:
            unattributed_count += 1
            add_violation(
                violations,
                "UNATTRIBUTED_IMPACT_VFX",
                ename,
                f"Impact VFX '{ename}' at F{ev_f} has no linked incoming projectile or impact_frame (ghost spark/explosion).",
                frame=ev_f,
            )
            continue
        else:
            imp_f = int(ev_imp)

        if imp_f is not None and ev_f < imp_f:
            premature_count += 1
            add_violation(
                violations,
                "PREMATURE_DETONATION",
                ename,
                f"Impact VFX '{ename}' activated at F{ev_f} before authoritative impact_frame F{imp_f}.",
                frame=ev_f,
                details={"fx_first_frame": ev_f, "impact_frame": imp_f, "projectile_id": pid},
            )

    return {
        "events_requested": checked + skipped_events,
        "events_checked": checked,
        "events_skipped": skipped_events,
        "premature_detonations": premature_count,
        "unattributed_vfx": unattributed_count,
        "timing_conflicts": conflict_count,
    }


def run_audit(data: Dict[str, Any]) -> Dict[str, Any]:
    """Run all physics, ballistics, and VFX audits on canonical telemetry dict (fail-closed)."""
    violations: List[Dict[str, Any]] = []

    if not isinstance(data, dict):
        add_violation(violations, "INVALID_SCHEMA", "root", f"Telemetry root must be a JSON object, got {type(data).__name__}.")
        return {
            "status": "FAIL",
            "violation_count": len(violations),
            "meta": {"fps": 24.0, "forward_axis": "+Y"},
            "coverage": {"total_checks_executed": 0, "audited_domains": [], "partial_audit": True},
            "violations": violations,
        }

    meta = data.get("meta", {}) if isinstance(data.get("meta"), dict) else {}
    raw_fps = meta.get("fps", 24.0)
    if not _is_finite_num(raw_fps) or float(raw_fps) <= 0.0:
        add_violation(violations, "INVALID_TIMEBASE", "meta", f"meta.fps must be finite and > 0, got {raw_fps!r}.")
        fps = 24.0
    else:
        fps = float(raw_fps)
    default_fwd_axis = str(meta.get("forward_axis", "+Y"))

    # Fail-closed guard against piping raw thruster_solver.py output directly into audit_newton_physics.py
    canonical_keys = {
        "crafts", "ordnance", "weapons", "clearances", "zerog_vfx", "symmetry_checks",
        "opening_state", "thruster_allocations", "evasion_checks", "muzzle_clips",
        "muzzle_flashes", "impact_events", "vfx_events",
    }
    if not any(k in data for k in canonical_keys) and ("frames" in data and ("thrusters" in data or "summary" in data)):
        add_violation(
            violations,
            "UNSUPPORTED_INPUT_SCHEMA",
            "root",
            (
                "Input looks like raw thruster_solver.py output (top-level 'frames'/'thrusters'/'summary') rather than "
                "canonical audit telemetry. Embed it under 'crafts': [{'name': ..., 'mass_kg': ..., 'inertia_kgm2': ..., "
                "'thrusters': ..., 'frames': ...}] or 'thruster_allocations': [...]."
            ),
        )

    thr = dict(DEFAULT_THRESHOLDS)
    if isinstance(data.get("thresholds"), dict):
        thr.update(data["thresholds"])

    raw_crafts = data.get("crafts", [])
    craft_summaries, craft_lookup = audit_crafts(
        raw_crafts, fps, default_fwd_axis, thr, violations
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

    domain_details = {
        "crafts": {
            "requested": len(raw_crafts),
            "executed": len(craft_summaries),
            "skipped": max(0, len(raw_crafts) - len(craft_summaries)),
        },
        "ordnance": {
            "requested": int(ordnance_summary.get("ordnance_requested", len(ordnance_items))),
            "executed": int(ordnance_summary["ordnance_checked"]),
            "skipped": int(ordnance_summary.get("ordnance_skipped", 0)),
        },
        "clearances": {
            "requested": int(env_summary.get("clearance_pairs_requested", env_summary["clearance_pairs_checked"])),
            "executed": int(env_summary["clearance_pairs_checked"]),
            "skipped": int(env_summary.get("clearance_pairs_skipped", 0)),
        },
        "zerog_vfx": {
            "requested": int(env_summary.get("zerog_domains_requested", env_summary["zerog_domains_checked"])),
            "executed": int(env_summary["zerog_domains_checked"]),
            "skipped": int(env_summary.get("zerog_domains_skipped", 0)),
        },
        "symmetry": {
            "requested": int(env_summary.get("symmetry_requested", env_summary["symmetry_checked"])),
            "executed": int(env_summary["symmetry_checked"]),
            "skipped": int(env_summary.get("symmetry_skipped", 0)),
        },
        "opening_state": {
            "requested": int(env_summary.get("opening_state_checked", 0)),
            "executed": int(env_summary.get("opening_state_checked", 0)),
            "skipped": 0,
        },
        "thruster_allocation": {
            "requested": int(thruster_summary.get("crafts_requested", thruster_summary["crafts_checked"])),
            "executed": int(thruster_summary["crafts_checked"]),
            "skipped": max(
                0,
                int(thruster_summary.get("crafts_requested", thruster_summary["crafts_checked"]))
                - int(thruster_summary["crafts_checked"]),
            ),
        },
        "threat_triggered_evasion": {
            "requested": int(evasion_summary.get("segments_requested", evasion_summary["segments_checked"])),
            "executed": int(evasion_summary["segments_checked"]),
            "skipped": int(evasion_summary.get("segments_skipped", 0)),
        },
        "muzzle_back_penetration": {
            "requested": int(muzzle_summary.get("items_requested", muzzle_summary["items_checked"])),
            "executed": int(muzzle_summary["items_checked"]),
            "skipped": int(muzzle_summary.get("items_skipped", 0)),
        },
        "impact_causality": {
            "requested": int(causality_summary.get("events_requested", causality_summary["events_checked"])),
            "executed": int(causality_summary["events_checked"]),
            "skipped": int(causality_summary.get("events_skipped", 0)),
        },
    }
    domain_counts = {k: v["executed"] for k, v in domain_details.items()}
    audited_domains = [k for k, cnt in domain_counts.items() if cnt > 0]
    total_executed = sum(domain_counts.values())
    total_skipped = sum(v["skipped"] for v in domain_details.values())

    env_any_executed = (
        domain_counts["clearances"] > 0
        or domain_counts["zerog_vfx"] > 0
        or domain_counts["symmetry"] > 0
    )
    core_domain_status = {
        "crafts": domain_counts["crafts"] > 0,
        "ordnance": domain_counts["ordnance"] > 0,
        "thruster_allocation": domain_counts["thruster_allocation"] > 0,
        "threat_triggered_evasion": domain_counts["threat_triggered_evasion"] > 0,
        "muzzle_back_penetration": domain_counts["muzzle_back_penetration"] > 0,
        "impact_causality": domain_counts["impact_causality"] > 0,
        "environment": env_any_executed,
    }
    missing_core_domains = [k for k, ok in core_domain_status.items() if not ok]

    required_domains = data.get("required_domains") or meta.get("required_domains")
    missing_required: List[str] = []
    if isinstance(required_domains, list) and required_domains:
        for req_d in required_domains:
            rd = str(req_d)
            ok = core_domain_status[rd] if rd in core_domain_status else (domain_counts.get(rd, 0) > 0)
            if not ok:
                missing_required.append(rd)
        if missing_required:
            add_violation(
                violations,
                "MISSING_REQUIRED_AUDIT_DOMAIN",
                "root",
                f"Required audit domain(s) had 0 executed checks: {missing_required}.",
                details={"missing_required_domains": missing_required},
            )

    if total_executed == 0 and not violations:
        add_violation(
            violations,
            "EMPTY_AUDIT_SCOPE",
            "root",
            (
                "Zero physics or geometry checks were executed (empty telemetry or missing --config in --blend mode). "
                "Fail-closed gate refuses to emit PASS when nothing was audited."
            ),
        )

    coverage = {
        "total_checks_executed": total_executed,
        "total_checks_skipped": total_skipped,
        "audited_domains": audited_domains,
        "missing_core_domains": missing_core_domains,
        "partial_audit": (len(missing_required) > 0) if (isinstance(required_domains, list) and required_domains) else (len(missing_core_domains) > 0),
        "domains": domain_details,
        "counts": domain_counts,
        "requests": {k: v["requested"] for k, v in domain_details.items()},
    }

    status = "PASS" if not violations else "FAIL"
    return {
        "status": status,
        "violation_count": len(violations),
        "meta": {"fps": fps, "forward_axis": default_fwd_axis},
        "coverage": coverage,
        "crafts": craft_summaries,
        "ordnance": ordnance_summary,
        "environment": env_summary,
        "thruster_allocation": thruster_summary,
        "threat_triggered_evasion": evasion_summary,
        "muzzle_back_penetration": muzzle_summary,
        "impact_causality": causality_summary,
        "violations": violations,
    }


def _world_bmesh_and_bvh_from_object(obj: Any, depsgraph: Any) -> Tuple[Any, Any]:
    import bmesh
    from mathutils.bvhtree import BVHTree

    bm = bmesh.new()
    eo = obj.evaluated_get(depsgraph)
    me = eo.to_mesh()
    bm.from_mesh(me)
    eo.to_mesh_clear()
    bm.transform(eo.matrix_world)
    bm.verts.ensure_lookup_table()
    bm.edges.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    bvh = BVHTree.FromBMesh(bm)
    return bm, bvh


def _world_bvh_from_object(obj: Any, depsgraph: Any) -> Any:
    bm, bvh = _world_bmesh_and_bvh_from_object(obj, depsgraph)
    bm.free()
    return bvh


def _is_closed_mesh(bm: Any) -> bool:
    return len(bm.faces) >= 4 and len(bm.edges) >= 6 and all(len(e.link_faces) >= 2 for e in bm.edges)


def _point_inside_closed_bvh(point: Any, bvh: Any) -> bool:
    """3-ray majority-vote Jordan parity test for point-in-closed-mesh containment."""
    from mathutils import Vector

    rays = (
        Vector((0.57735027, 0.71234567, 0.39912345)).normalized(),
        Vector((-0.62131415, 0.31415926, 0.71782818)).normalized(),
        Vector((0.27182818, -0.86602540, 0.41931393)).normalized(),
    )
    odd_votes = 0
    for rdir in rays:
        hits = 0
        orig = Vector(point) + rdir * 1e-5
        for _ in range(64):
            loc, _, _, _ = bvh.ray_cast(orig, rdir)
            if loc is None:
                break
            hits += 1
            orig = loc + rdir * 1e-4
        if hits % 2 == 1:
            odd_votes += 1
    return odd_votes >= 2


def _mesh_connected_components(bm: Any) -> List[Tuple[Any, bool, List[int]]]:
    """Decompose BMesh into edge-connected islands: returns (sample_vert_co, is_closed, face_indices)."""
    bm.verts.ensure_lookup_table()
    bm.edges.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    visited_v: set[int] = set()
    components: List[Tuple[Any, bool, List[int]]] = []
    for start_v in bm.verts:
        if start_v.index in visited_v:
            continue
        stack = [start_v]
        visited_v.add(start_v.index)
        comp_verts = []
        comp_edge_ids: set[int] = set()
        comp_face_ids: set[int] = set()
        has_open_edge = False
        while stack:
            v = stack.pop()
            comp_verts.append(v)
            for e in v.link_edges:
                if e.index not in comp_edge_ids:
                    comp_edge_ids.add(e.index)
                    if len(e.link_faces) < 2:
                        has_open_edge = True
                nv = e.other_vert(v)
                if nv.index not in visited_v:
                    visited_v.add(nv.index)
                    stack.append(nv)
            for f in v.link_faces:
                comp_face_ids.add(f.index)
        is_closed = (len(comp_face_ids) >= 4 and len(comp_edge_ids) >= 6 and not has_open_edge)
        components.append((comp_verts[0].co.copy(), is_closed, sorted(comp_face_ids)))
    return components


def _closed_submesh_bvh(bm: Any, full_bvh: Any, components: List[Tuple[Any, bool, List[int]]]) -> Tuple[Any, Optional[Any]]:
    """Return (bvh_of_closed_components, temp_bm_to_free_or_None)."""
    closed_comps = [c for c in components if c[1]]
    if not closed_comps:
        return None, None
    if len(closed_comps) == len(components):
        return full_bvh, None
    import bmesh
    from mathutils.bvhtree import BVHTree

    keep_faces: set[int] = set()
    for _, _, fids in closed_comps:
        keep_faces.update(fids)
    bm_closed = bm.copy()
    bm_closed.faces.ensure_lookup_table()
    del_faces = [f for f in bm_closed.faces if f.index not in keep_faces]
    if del_faces:
        bmesh.ops.delete(bm_closed, geom=del_faces, context="FACES")
    bvh_closed = BVHTree.FromBMesh(bm_closed)
    return bvh_closed, bm_closed


def _exact_mesh_clearance(
    bm_a: Any,
    bvh_a: Any,
    bm_b: Any,
    bvh_b: Any,
    *,
    allow_containment: bool = False,
) -> Tuple[float, bool, bool]:
    """Compute exact minimum 3D surface clearance (vertex-face + edge-edge + multi-component closed-solid containment)."""
    if bvh_a.overlap(bvh_b):
        return 0.0, True, False

    if not allow_containment:
        comps_a = _mesh_connected_components(bm_a)
        comps_b = _mesh_connected_components(bm_b)
        bvh_b_closed, tmp_bm_b = _closed_submesh_bvh(bm_b, bvh_b, comps_b)
        try:
            if bvh_b_closed is not None:
                for sample_co, _, _ in comps_a:
                    if _point_inside_closed_bvh(sample_co, bvh_b_closed):
                        return 0.0, True, True
        finally:
            if tmp_bm_b is not None:
                tmp_bm_b.free()
        bvh_a_closed, tmp_bm_a = _closed_submesh_bvh(bm_a, bvh_a, comps_a)
        try:
            if bvh_a_closed is not None:
                for sample_co, _, _ in comps_b:
                    if _point_inside_closed_bvh(sample_co, bvh_a_closed):
                        return 0.0, True, True
        finally:
            if tmp_bm_a is not None:
                tmp_bm_a.free()

    best_d = float("inf")
    # 1) Upper bound from vertices, edge midpoints, and face centers -> opponent BVH
    for bm_src, bvh_dst in ((bm_a, bvh_b), (bm_b, bvh_a)):
        for v in bm_src.verts:
            _, _, _, d = bvh_dst.find_nearest(v.co)
            if d is not None and d < best_d:
                best_d = d
        for e in bm_src.edges:
            mid = (e.verts[0].co + e.verts[1].co) * 0.5
            _, _, _, d = bvh_dst.find_nearest(mid)
            if d is not None and d < best_d:
                best_d = d
        for f in bm_src.faces:
            _, _, _, d = bvh_dst.find_nearest(f.calc_center_median())
            if d is not None and d < best_d:
                best_d = d

    if math.isinf(best_d):
        return 9999.0, False, False

    # 2) Exact edge-to-edge minimum distance with provably-sound triangle-inequality pruning:
    #    for any point p on edge e of half-length L/2 around midpoint m, dist(p, B) >= dist(m, B) - L/2.
    def _candidate_edges(bm_src: Any, bvh_dst: Any) -> List[Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]]:
        cands = []
        for e in bm_src.edges:
            v0, v1 = e.verts[0].co, e.verts[1].co
            p0 = (float(v0.x), float(v0.y), float(v0.z))
            p1 = (float(v1.x), float(v1.y), float(v1.z))
            half_len = 0.5 * v_norm(v_sub(p1, p0))
            mid = (v0 + v1) * 0.5
            _, _, _, md = bvh_dst.find_nearest(mid)
            if md is not None and (md - half_len) < best_d - 1e-9:
                mn = (min(p0[0], p1[0]), min(p0[1], p1[1]), min(p0[2], p1[2]))
                mx = (max(p0[0], p1[0]), max(p0[1], p1[1]), max(p0[2], p1[2]))
                cands.append((p0, p1, mn, mx))
        return cands

    edges_a = _candidate_edges(bm_a, bvh_b)
    edges_b = _candidate_edges(bm_b, bvh_a)
    for p0, p1, mn_a, mx_a in edges_a:
        for q0, q1, mn_b, mx_b in edges_b:
            # Fast 3D AABB lower-bound rejection
            dx = max(0.0, mn_b[0] - mx_a[0], mn_a[0] - mx_b[0])
            dy = max(0.0, mn_b[1] - mx_a[1], mn_a[1] - mx_b[1])
            dz = max(0.0, mn_b[2] - mx_a[2], mn_a[2] - mx_b[2])
            if dx * dx + dy * dy + dz * dz >= best_d * best_d:
                continue
            d_ee = _segment_segment_distance(p0, p1, q0, q1)
            if d_ee < best_d:
                best_d = d_ee

    return best_d, False, False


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
    craft_missing_u: Dict[str, Dict[str, str]] = {c["name"]: {} for c in craft_cfgs}
    craft_missing_props: Dict[str, set[str]] = {c["name"]: set() for c in craft_cfgs}

    clearance_cfgs = config.get("clearance_pairs", [])
    base_sampled_frames = list(range(frame_start, frame_end + 1, step))
    base_frame_set = set(base_sampled_frames)

    # Always include explicitly specified clearance frames even when step > 1!
    explicit_extra_frames: set[int] = set()
    for pcfg in clearance_cfgs:
        wf = pcfg.get("frames")
        if isinstance(wf, list):
            for f_req in wf:
                explicit_extra_frames.add(int(f_req))
    all_eval_frames = sorted(base_frame_set | explicit_extra_frames)
    pair_eval_counts: List[int] = [0] * len(clearance_cfgs)

    # Optional scene-verified VFX visibility for impact_events that name a Blender object
    event_obj_visible_frames: Dict[int, List[int]] = {}
    for idx_ev, ev_cfg in enumerate(telemetry["impact_events"]):
        if isinstance(ev_cfg, dict) and ev_cfg.get("object"):
            event_obj_visible_frames[idx_ev] = []

    for fnum in all_eval_frames:
        scene.frame_set(fnum)
        depsgraph = bpy.context.evaluated_depsgraph_get()
        in_base = fnum in base_frame_set

        if in_base:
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
                if t_prop:
                    if t_prop in eo:
                        entry["throttle"] = float(eo[t_prop])
                    else:
                        craft_missing_props[cname].add(str(t_prop))
                r_prop = ccfg.get("retro_prop")
                if r_prop:
                    if r_prop in eo:
                        entry["retro_active"] = bool(eo[r_prop])
                    else:
                        craft_missing_props[cname].add(str(r_prop))
                u_props = ccfg.get("thruster_props")
                if isinstance(u_props, dict):
                    u_vals: Dict[str, float] = {}
                    for t_name, p_name in u_props.items():
                        if p_name in eo:
                            u_vals[t_name] = float(eo[p_name])
                        else:
                            craft_missing_u[cname][str(t_name)] = str(p_name)
                    entry["thruster_u"] = u_vals
                craft_frames[cname].append(entry)

            for idx_ev, vis_list in event_obj_visible_frames.items():
                ev_obj_name = telemetry["impact_events"][idx_ev]["object"]
                ev_obj = bpy.data.objects.get(ev_obj_name)
                if ev_obj is None:
                    raise KeyError(f"Impact event object '{ev_obj_name}' not found in {blend_path}.")
                if not ev_obj.evaluated_get(depsgraph).hide_render:
                    vis_list.append(fnum)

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

        for idx_p, pcfg in enumerate(clearance_cfgs):
            watch_frames = pcfg.get("frames")
            if watch_frames is not None:
                if fnum not in [int(x) for x in watch_frames]:
                    continue
            elif not in_base:
                continue
            oa = bpy.data.objects.get(pcfg["a"])
            ob = bpy.data.objects.get(pcfg["b"])
            if oa is None or ob is None:
                raise KeyError(f"Clearance objects '{pcfg['a']}', '{pcfg['b']}' not found.")
            bm_a, bvh_a = _world_bmesh_and_bvh_from_object(oa, depsgraph)
            bm_b, bvh_b = _world_bmesh_and_bvh_from_object(ob, depsgraph)
            min_dist, overlaps, contained = _exact_mesh_clearance(
                bm_a,
                bvh_a,
                bm_b,
                bvh_b,
                allow_containment=bool(pcfg.get("allow_containment", False)),
            )
            bm_a.free()
            bm_b.free()
            pair_eval_counts[idx_p] += 1
            cl_entry: Dict[str, Any] = {
                "pair": [pcfg["a"], pcfg["b"]],
                "frame": fnum,
                "min_distance_m": 0.0 if overlaps else min_dist,
                "overlap": bool(overlaps),
                "contained": bool(contained),
            }
            if pcfg.get("required_m") is not None:
                cl_entry["required_clearance_m"] = float(pcfg["required_m"])
            elif pcfg.get("required_clearance_m") is not None:
                cl_entry["required_clearance_m"] = float(pcfg["required_clearance_m"])
            telemetry["clearances"].append(cl_entry)

    for idx_p, pcfg in enumerate(clearance_cfgs):
        if pair_eval_counts[idx_p] == 0:
            telemetry["clearances"].append({
                "pair": [pcfg["a"], pcfg["b"]],
                "empty_frame_scope": True,
            })

    for idx_ev, vis_list in event_obj_visible_frames.items():
        ev_dict = dict(telemetry["impact_events"][idx_ev])
        ev_dict["scene_object_checked"] = True
        ev_dict["scene_visible_frames"] = list(vis_list)
        if vis_list:
            ev_dict["fx_frames"] = vis_list
        else:
            ev_dict["scene_object_never_visible"] = True
        telemetry["impact_events"][idx_ev] = ev_dict

    for ccfg in craft_cfgs:
        cname = ccfg["name"]
        c_entry: Dict[str, Any] = {
            "name": cname,
            "class": ccfg.get("class", "fighter"),
            "forward_axis": ccfg.get("forward_axis", config.get("forward_axis", "+Y")),
            "max_g": ccfg.get("max_g"),
            "frames": craft_frames[cname],
        }
        if "mass_kg" in ccfg:
            c_entry["mass_kg"] = ccfg["mass_kg"]
        if "inertia_kgm2" in ccfg:
            c_entry["inertia_kgm2"] = ccfg["inertia_kgm2"]
        if "thrusters" in ccfg:
            c_entry["thrusters"] = ccfg["thrusters"]
        if craft_missing_u[cname]:
            c_entry["missing_thruster_props"] = craft_missing_u[cname]
        if craft_missing_props[cname]:
            c_entry["missing_craft_props"] = sorted(craft_missing_props[cname])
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

        has_neg_faces = len(bm_neg.faces) > 0
        has_pos_faces = len(bm_pos.faces) > 0
        max_gap = 0.0
        sample_count = 0
        unmatched_points = 0
        sample_pts = [v.co for v in bm.verts] + [f.calc_center_median() for f in bm.faces]
        for pt in sample_pts:
            if not (y_min <= pt.y <= y_max and z_min <= pt.z <= z_max):
                continue
            if pt.x > 0.05:
                sample_count += 1
                if not has_neg_faces:
                    unmatched_points += 1
                else:
                    _, _, _, d = bvh_neg_mirrored.find_nearest(pt)
                    if d is None:
                        unmatched_points += 1
                    elif d > max_gap:
                        max_gap = d
            elif pt.x < -0.05:
                sample_count += 1
                if not has_pos_faces:
                    unmatched_points += 1
                else:
                    mirrored = Vector((-pt.x, pt.y, pt.z))
                    _, _, _, d = bvh_pos.find_nearest(mirrored)
                    if d is None:
                        unmatched_points += 1
                    elif d > max_gap:
                        max_gap = d
        bm.free()
        bm_neg.free()
        bm_pos.free()
        sym_entry: Dict[str, Any] = {
            "name": scfg["name"],
            "max_gap_m": None if (unmatched_points > 0 or sample_count == 0) else max_gap,
            "sample_count": sample_count,
            "unmatched_points": unmatched_points,
            "has_pos_faces": has_pos_faces,
            "has_neg_faces": has_neg_faces,
        }
        if scfg.get("tolerance_m") is not None:
            sym_entry["tolerance_m"] = float(scfg["tolerance_m"])
        telemetry["symmetry_checks"].append(sym_entry)

    # Zero-G fluid domains
    grav_scale = 1.0 if (scene.use_gravity and any(abs(x) > 1e-6 for x in scene.gravity)) else 0.0
    for dname in config.get("fluid_domains", []):
        obj = bpy.data.objects.get(dname)
        if obj is None:
            raise KeyError(f"Fluid domain '{dname}' not found.")
        found_domain = False
        for mod in obj.modifiers:
            if mod.type == "FLUID" and mod.fluid_type == "DOMAIN":
                found_domain = True
                ds = mod.domain_settings
                telemetry["zerog_vfx"].append({
                    "name": dname,
                    "gravity_weight": float(ds.effector_weights.gravity) * grav_scale,
                    "buoyancy_density": float(ds.alpha),
                    "buoyancy_heat": float(ds.beta),
                })
        if not found_domain:
            telemetry["zerog_vfx"].append({
                "name": dname,
                "missing_fluid_domain_modifier": True,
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
