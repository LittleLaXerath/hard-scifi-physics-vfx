"""6-DoF rigid-body Newtonian inverse dynamics & thruster allocation solver.

Zero external dependencies (Python 3 stdlib only; works inside Blender 5.x
embedded Python and standalone hosts identically).

Coordinate convention (Blender spaceflight standard):
- +X: Starboard (right wing)
- +Y: Forward (nose)
- +Z: Dorsal (up)
- Quaternions: unit (w, x, y, z) rotating body frame -> world frame.
"""
from __future__ import annotations

import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

G_STD = 9.80665
Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]

VALID_THRUSTER_KINDS = ("main", "rcs_trans", "rcs_rot")


@dataclass(frozen=True)
class ThrusterSpec:
    """Physical thruster attached to a rigid body in body-frame coordinates."""

    name: str
    pos_m: Vec3
    thrust_dir: Vec3  # Reaction force direction applied ON the craft body
    max_force_n: float
    kind: str = "rcs_rot"  # "main" | "rcs_trans" | "rcs_rot"
    weight: float = 1.0

    def __post_init__(self) -> None:
        if not str(self.name).strip():
            raise ValueError("Thruster name cannot be empty or whitespace.")
        if self.kind not in VALID_THRUSTER_KINDS:
            raise ValueError(f"Thruster '{self.name}' invalid kind '{self.kind}'; expected one of {VALID_THRUSTER_KINDS}.")
        if not math.isfinite(self.max_force_n) or self.max_force_n <= 0.0:
            raise ValueError(f"Thruster '{self.name}' max_force_n must be finite and > 0, got {self.max_force_n}.")
        if not math.isfinite(self.weight) or self.weight <= 0.0:
            raise ValueError(f"Thruster '{self.name}' weight must be finite and > 0, got {self.weight}.")
        if not all(math.isfinite(c) for c in self.pos_m):
            raise ValueError(f"Thruster '{self.name}' pos_m must be finite, got {self.pos_m}.")
        if not all(math.isfinite(c) for c in self.thrust_dir):
            raise ValueError(f"Thruster '{self.name}' thrust_dir must be finite, got {self.thrust_dir}.")
        n = _v_norm(self.thrust_dir)
        if n < 1e-9:
            raise ValueError(f"Thruster '{self.name}' thrust_dir cannot be zero.")

    def unit_dir(self) -> Vec3:
        n = _v_norm(self.thrust_dir)
        return (self.thrust_dir[0] / n, self.thrust_dir[1] / n, self.thrust_dir[2] / n)

    def force_unit_n(self) -> Vec3:
        d = self.unit_dir()
        return (d[0] * self.max_force_n, d[1] * self.max_force_n, d[2] * self.max_force_n)

    def torque_unit_nm(self) -> Vec3:
        f = self.force_unit_n()
        return _v_cross(self.pos_m, f)

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


def _v_add(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _v_sub(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _v_scale(a: Sequence[float], s: float) -> Vec3:
    return (a[0] * s, a[1] * s, a[2] * s)


def _v_dot(a: Sequence[float], b: Sequence[float]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _v_cross(a: Sequence[float], b: Sequence[float]) -> Vec3:
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def _v_norm(a: Sequence[float]) -> float:
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def quat_normalize(q: Sequence[float]) -> Quat:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return (w / n, x / n, y / n, z / n)


def quat_conj(q: Sequence[float]) -> Quat:
    return (float(q[0]), -float(q[1]), -float(q[2]), -float(q[3]))


def quat_mul(a: Sequence[float], b: Sequence[float]) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_rotate_vec(q_wxyz: Sequence[float], v: Sequence[float]) -> Vec3:
    """Rotate body vector v into world frame via unit quaternion (w, x, y, z)."""
    w, x, y, z = quat_normalize(q_wxyz)
    vx, vy, vz = float(v[0]), float(v[1]), float(v[2])
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def quat_unrotate_vec(q_wxyz: Sequence[float], v_world: Sequence[float]) -> Vec3:
    """Transform world vector into body frame via q^{-1} v."""
    return quat_rotate_vec(quat_conj(quat_normalize(q_wxyz)), v_world)


def quat_from_axis_angle(axis: Sequence[float], angle_rad: float) -> Quat:
    n = _v_norm(axis)
    if n < 1e-12 or abs(angle_rad) < 1e-15:
        return (1.0, 0.0, 0.0, 0.0)
    ux, uy, uz = axis[0] / n, axis[1] / n, axis[2] / n
    half = 0.5 * angle_rad
    s = math.sin(half)
    return (math.cos(half), ux * s, uy * s, uz * s)


def quat_to_log_vec(dq: Sequence[float]) -> Vec3:
    """Map relative rotation quaternion dq to axis-angle rotation vector (rad)."""
    w, x, y, z = quat_normalize(dq)
    if w < 0.0:
        w, x, y, z = -w, -x, -y, -z
    vn = math.sqrt(x * x + y * y + z * z)
    if vn < 1e-11:
        return (2.0 * x, 2.0 * y, 2.0 * z)
    ang = 2.0 * math.atan2(vn, max(-1.0, min(1.0, w)))
    scale = ang / vn
    return (x * scale, y * scale, z * scale)


def ensure_quat_continuity(quats_wxyz: Sequence[Sequence[float]]) -> List[Quat]:
    """Unwrap quaternion sign flips so consecutive samples lie on the same hemisphere."""
    out: List[Quat] = []
    for raw in quats_wxyz:
        q = quat_normalize(raw)
        if out:
            prev = out[-1]
            if q[0] * prev[0] + q[1] * prev[1] + q[2] * prev[2] + q[3] * prev[3] < 0.0:
                q = (-q[0], -q[1], -q[2], -q[3])
        out.append(q)
    return out


def c3_smoothstep(u: float) -> float:
    """Degree-7 septic smoothstep (C3 continuous: s'=s''=s'''=0 at u=0,1)."""
    t = max(0.0, min(1.0, float(u)))
    t2 = t * t
    t4 = t2 * t2
    return t4 * (35.0 - 84.0 * t + 70.0 * t2 - 20.0 * t2 * t)


def c3_smoothstep_derivs(u: float) -> Tuple[float, float, float, float]:
    """Return (s, ds/du, d2s/du2, d3s/du3) for the degree-7 septic smoothstep."""
    t = max(0.0, min(1.0, float(u)))
    om = 1.0 - t
    t2 = t * t
    om2 = om * om
    s = c3_smoothstep(t)
    ds = 140.0 * t2 * t * om2 * om
    d2s = 420.0 * t2 * om2 * (1.0 - 2.0 * t)
    d3s = 840.0 * t * om * (1.0 - 5.0 * t + 5.0 * t2)
    return s, ds, d2s, d3s


def fly_by_wire_fighter_preset(
    mass_kg: float = 12000.0,
    *,
    include_trim_rcs: bool = True,
) -> List[ThrusterSpec]:
    """Return the Fly-by-Wire vacuum space fighter thruster preset.

    Zero aerodynamic lift/drag:
    - Main_L / Main_R: dorsal/aft axial +Y propulsion through CoM plane.
    - RCS_Ventral_CoM: zero-lever-arm ventral +Z centripetal lift at CoM (tau = 0).
    - RCS_Aft_Pitch_Top / Bot: aft tail pitch RCS (-Y arm) for nose-up/down moments.
    - RCS_Port_Top / Bot & RCS_Starboard_Top / Bot: wingtip pure roll couples.
    - RCS_Keel_Left / Right: ventral keel / aft yaw RCS.
    - Optional zero-moment CoM trim RCS (dorsal -Z, lateral +-X, retro -Y) for full 6-DoF authority.
    """
    w_force = float(mass_kg) * G_STD
    thrusters = [
        ThrusterSpec("Main_L", (-1.1, -4.5, 0.0), (0.0, 1.0, 0.0), 3.5 * w_force, kind="main", weight=1.0),
        ThrusterSpec("Main_R", (1.1, -4.5, 0.0), (0.0, 1.0, 0.0), 3.5 * w_force, kind="main", weight=1.0),
        ThrusterSpec("RCS_Ventral_CoM", (0.0, 0.0, -0.7), (0.0, 0.0, 1.0), 14.0 * w_force, kind="rcs_trans", weight=1.0),
        ThrusterSpec("RCS_Aft_Pitch_Top", (0.0, -5.5, 0.6), (0.0, 0.0, -1.0), 0.8 * w_force, kind="rcs_rot", weight=1.0),
        ThrusterSpec("RCS_Aft_Pitch_Bot", (0.0, -5.5, -0.6), (0.0, 0.0, 1.0), 0.8 * w_force, kind="rcs_rot", weight=1.0),
        ThrusterSpec("RCS_Port_Top", (-5.5, 0.0, 0.1), (0.0, 0.0, -1.0), 0.45 * w_force, kind="rcs_rot", weight=1.0),
        ThrusterSpec("RCS_Port_Bot", (-5.5, 0.0, -0.1), (0.0, 0.0, 1.0), 0.45 * w_force, kind="rcs_rot", weight=1.0),
        ThrusterSpec("RCS_Starboard_Top", (5.5, 0.0, 0.1), (0.0, 0.0, -1.0), 0.45 * w_force, kind="rcs_rot", weight=1.0),
        ThrusterSpec("RCS_Starboard_Bot", (5.5, 0.0, -0.1), (0.0, 0.0, 1.0), 0.45 * w_force, kind="rcs_rot", weight=1.0),
        ThrusterSpec("RCS_Keel_Left", (-0.2, -5.5, 0.0), (1.0, 0.0, 0.0), 0.6 * w_force, kind="rcs_rot", weight=1.0),
        ThrusterSpec("RCS_Keel_Right", (0.2, -5.5, 0.0), (-1.0, 0.0, 0.0), 0.6 * w_force, kind="rcs_rot", weight=1.0),
    ]
    if include_trim_rcs:
        thrusters.extend([
            ThrusterSpec("RCS_Dorsal_CoM", (0.0, 0.0, 0.7), (0.0, 0.0, -1.0), 4.0 * w_force, kind="rcs_trans", weight=1.5),
            ThrusterSpec("RCS_Side_Port", (-1.2, 0.0, 0.0), (1.0, 0.0, 0.0), 4.0 * w_force, kind="rcs_trans", weight=1.5),
            ThrusterSpec("RCS_Side_Starboard", (1.2, 0.0, 0.0), (-1.0, 0.0, 0.0), 4.0 * w_force, kind="rcs_trans", weight=1.5),
            ThrusterSpec("RCS_Retro_L", (-1.1, 4.0, 0.0), (0.0, -1.0, 0.0), 1.8 * w_force, kind="rcs_trans", weight=1.5),
            ThrusterSpec("RCS_Retro_R", (1.1, 4.0, 0.0), (0.0, -1.0, 0.0), 1.8 * w_force, kind="rcs_trans", weight=1.5),
        ])
    return thrusters


def parse_thrusters(raw_list: Iterable[Any]) -> List[ThrusterSpec]:
    out: List[ThrusterSpec] = []
    seen_names: set[str] = set()
    for item in raw_list:
        if isinstance(item, ThrusterSpec):
            sp = item
        elif isinstance(item, dict):
            sp = ThrusterSpec(
                name=str(item["name"]),
                pos_m=(float(item["pos_m"][0]), float(item["pos_m"][1]), float(item["pos_m"][2])),
                thrust_dir=(float(item["thrust_dir"][0]), float(item["thrust_dir"][1]), float(item["thrust_dir"][2])),
                max_force_n=float(item["max_force_n"]),
                kind=str(item.get("kind", item.get("type", "rcs_rot"))),
                weight=float(item.get("weight", 1.0)),
            )
        else:
            raise TypeError(f"Unsupported thruster item type: {type(item)}")
        if sp.name in seen_names:
            raise ValueError(f"Duplicate thruster name '{sp.name}'; all thruster names must be unique.")
        seen_names.add(sp.name)
        out.append(sp)
    return out


def _normalize_inertia(inertia_kgm2: Any) -> Tuple[Vec3, Vec3, Vec3]:
    """Accept 3-element diagonal (Ixx, Iyy, Izz) or 3x3 inertia tensor."""
    if len(inertia_kgm2) == 3 and not isinstance(inertia_kgm2[0], (list, tuple)):
        ixx, iyy, izz = float(inertia_kgm2[0]), float(inertia_kgm2[1]), float(inertia_kgm2[2])
        return ((ixx, 0.0, 0.0), (0.0, iyy, 0.0), (0.0, 0.0, izz))
    if len(inertia_kgm2) == 3 and len(inertia_kgm2[0]) == 3:
        return (
            (float(inertia_kgm2[0][0]), float(inertia_kgm2[0][1]), float(inertia_kgm2[0][2])),
            (float(inertia_kgm2[1][0]), float(inertia_kgm2[1][1]), float(inertia_kgm2[1][2])),
            (float(inertia_kgm2[2][0]), float(inertia_kgm2[2][1]), float(inertia_kgm2[2][2])),
        )
    raise ValueError("inertia_kgm2 must be a 3-vector (Ixx, Iyy, Izz) or 3x3 matrix.")


def _mat3_mul_vec(mat: Tuple[Vec3, Vec3, Vec3], v: Vec3) -> Vec3:
    return (_v_dot(mat[0], v), _v_dot(mat[1], v), _v_dot(mat[2], v))


def compute_body_kinematics(
    positions: Sequence[Sequence[float]],
    quats_wxyz: Sequence[Sequence[float]],
    times_s: Sequence[float],
    *,
    gravity_world: Vec3 = (0.0, 0.0, 0.0),
) -> Dict[str, List[Vec3]]:
    """Compute world/body linear and angular kinematics on uniform or non-uniform timestamps."""
    n = len(positions)
    if n < 3 or len(quats_wxyz) != n or len(times_s) != n:
        raise ValueError("positions, quats_wxyz, and times_s must have identical length >= 3.")
    ts = [float(t) for t in times_s]
    for i in range(n - 1):
        if ts[i + 1] <= ts[i]:
            raise ValueError(f"times_s must be strictly increasing (t[{i}]={ts[i]}, t[{i+1}]={ts[i+1]}).")

    pts: List[Vec3] = [(float(p[0]), float(p[1]), float(p[2])) for p in positions]
    qs = ensure_quat_continuity(quats_wxyz)

    vel_w: List[Vec3] = [(0.0, 0.0, 0.0)] * n
    acc_w: List[Vec3] = [(0.0, 0.0, 0.0)] * n

    for i in range(1, n - 1):
        dt0 = ts[i] - ts[i - 1]
        dt1 = ts[i + 1] - ts[i]
        vp = _v_scale(_v_sub(pts[i], pts[i - 1]), 1.0 / dt0)
        vn = _v_scale(_v_sub(pts[i + 1], pts[i]), 1.0 / dt1)
        vel_w[i] = _v_scale(_v_add(_v_scale(vn, dt0), _v_scale(vp, dt1)), 1.0 / (dt0 + dt1))
        acc_w[i] = _v_scale(_v_sub(vn, vp), 2.0 / (dt0 + dt1))

    dt0 = ts[1] - ts[0]
    dtn = ts[-1] - ts[-2]
    vp0 = _v_scale(_v_sub(pts[1], pts[0]), 1.0 / dt0)
    vpn = _v_scale(_v_sub(pts[-1], pts[-2]), 1.0 / dtn)
    vel_w[0] = _v_sub(vp0, _v_scale(acc_w[1], 0.5 * dt0))
    vel_w[-1] = _v_add(vpn, _v_scale(acc_w[-2], 0.5 * dtn))
    if n >= 4:
        r0 = (ts[1] - ts[0]) / (ts[2] - ts[1])
        rn = (ts[-1] - ts[-2]) / (ts[-2] - ts[-3])
        acc_w[0] = _v_sub(acc_w[1], _v_scale(_v_sub(acc_w[2], acc_w[1]), r0))
        acc_w[-1] = _v_add(acc_w[-2], _v_scale(_v_sub(acc_w[-2], acc_w[-3]), rn))
    else:
        acc_w[0] = acc_w[1]
        acc_w[-1] = acc_w[1]

    omega_mid: List[Vec3] = []
    for j in range(n - 1):
        dq = quat_mul(quat_conj(qs[j]), qs[j + 1])
        dtheta = quat_to_log_vec(dq)
        omega_mid.append(_v_scale(dtheta, 1.0 / (ts[j + 1] - ts[j])))

    omega_b: List[Vec3] = [(0.0, 0.0, 0.0)] * n
    alpha_b: List[Vec3] = [(0.0, 0.0, 0.0)] * n
    for i in range(1, n - 1):
        dt_prev = ts[i] - ts[i - 1]
        dt_next = ts[i + 1] - ts[i]
        omega_b[i] = _v_scale(
            _v_add(_v_scale(omega_mid[i], dt_prev), _v_scale(omega_mid[i - 1], dt_next)),
            1.0 / (dt_prev + dt_next),
        )
        alpha_b[i] = _v_scale(_v_sub(omega_mid[i], omega_mid[i - 1]), 2.0 / (dt_prev + dt_next))

    omega_b[0] = _v_sub(omega_mid[0], _v_scale(alpha_b[1], 0.5 * dt0))
    omega_b[-1] = _v_add(omega_mid[-1], _v_scale(alpha_b[-2], 0.5 * dtn))
    if n >= 4:
        r0 = (ts[1] - ts[0]) / (ts[2] - ts[1])
        rn = (ts[-1] - ts[-2]) / (ts[-2] - ts[-3])
        alpha_b[0] = _v_sub(alpha_b[1], _v_scale(_v_sub(alpha_b[2], alpha_b[1]), r0))
        alpha_b[-1] = _v_add(alpha_b[-2], _v_scale(_v_sub(alpha_b[-2], alpha_b[-3]), rn))
    else:
        alpha_b[0] = alpha_b[1]
        alpha_b[-1] = alpha_b[1]

    acc_b: List[Vec3] = []
    for i in range(n):
        net_acc_w = _v_sub(acc_w[i], gravity_world)
        acc_b.append(quat_unrotate_vec(qs[i], net_acc_w))

    return {
        "vel_world": vel_w,
        "acc_world": acc_w,
        "acc_body": acc_b,
        "omega_body": omega_b,
        "alpha_body": alpha_b,
    }


def _solve_linear_system(mat: List[List[float]], rhs: List[float]) -> Optional[List[float]]:
    """Solve dense SPD / general square linear system via partial-pivoting Gaussian elimination."""
    m = len(rhs)
    if m == 0:
        return []
    aug = [list(mat[r]) + [rhs[r]] for r in range(m)]
    for col in range(m):
        piv = max(range(col, m), key=lambda r: abs(aug[r][col]))
        if abs(aug[piv][col]) < 1e-14:
            return None
        if piv != col:
            aug[col], aug[piv] = aug[piv], aug[col]
        inv_diag = 1.0 / aug[col][col]
        for j in range(col, m + 1):
            aug[col][j] *= inv_diag
        for r in range(m):
            if r == col:
                continue
            factor = aug[r][col]
            if abs(factor) < 1e-18:
                continue
            for j in range(col, m + 1):
                aug[r][j] -= factor * aug[col][j]
    return [aug[r][m] for r in range(m)]


def _quad_obj(H: List[List[float]], g: List[float], u: Sequence[float]) -> float:
    k = len(u)
    total = 0.0
    for i in range(k):
        ui = u[i]
        if ui == 0.0:
            continue
        hi = H[i]
        dot_row = 0.0
        for j in range(k):
            dot_row += hi[j] * u[j]
        total += 0.5 * ui * dot_row - g[i] * ui
    return total


def _solve_box_qp(
    H: List[List[float]],
    g: List[float],
    *,
    max_fista_iters: int = 300,
    tol: float = 1e-10,
) -> List[float]:
    """Solve min_{u in [0, 1]^K} 0.5 * u^T H u - g^T u for SPD matrix H."""
    k = len(g)
    if k == 0:
        return []

    # Diagonal preconditioning z_i = d_i * u_i in [0, d_i]
    d = [math.sqrt(max(1e-14, H[i][i])) for i in range(k)]
    inv_d = [1.0 / di for di in d]
    Hs = [[H[i][j] * inv_d[i] * inv_d[j] for j in range(k)] for i in range(k)]
    gs = [g[i] * inv_d[i] for i in range(k)]

    # Largest eigenvalue via power iteration
    v = [1.0 / math.sqrt(k)] * k
    lip = 1.0
    for _ in range(16):
        hv = [sum(Hs[i][j] * v[j] for j in range(k)) for i in range(k)]
        vn = math.sqrt(sum(val * val for val in hv))
        if vn < 1e-14:
            lip = 1.0
            break
        v = [val / vn for val in hv]
        lip = vn
    step = 0.98 / max(lip, 1e-12)

    z = [0.0] * k
    y = [0.0] * k
    t = 1.0

    for _ in range(max_fista_iters):
        grad_y = [sum(Hs[i][j] * y[j] for j in range(k)) - gs[i] for i in range(k)]
        z_new = [max(0.0, min(d[i], y[i] - step * grad_y[i])) for i in range(k)]

        # KKT check on z_new every 20 iterations
        diff_max = max(abs(z_new[i] - z[i]) for i in range(k))
        # Adaptive restart when momentum opposes gradient step
        dot_restart = sum((y[i] - z_new[i]) * (z_new[i] - z[i]) for i in range(k))
        if dot_restart > 0.0:
            z = z_new
            y = list(z_new)
            t = 1.0
        else:
            t_new = 0.5 * (1.0 + math.sqrt(1.0 + 4.0 * t * t))
            beta = (t - 1.0) / t_new
            y = [max(0.0, min(d[i], z_new[i] + beta * (z_new[i] - z[i]))) for i in range(k)]
            z = z_new
            t = t_new

        if diff_max < tol:
            break

    u = [max(0.0, min(1.0, z[i] * inv_d[i])) for i in range(k)]
    best_u = list(u)
    best_obj = _quad_obj(H, g, best_u)

    # Exact active-set linear polish to snap free variables to machine precision
    eps_act = 1e-6
    lower = {i for i in range(k) if u[i] <= eps_act}
    upper = {i for i in range(k) if u[i] >= 1.0 - eps_act}
    free = [i for i in range(k) if i not in lower and i not in upper]
    visited_states = set()

    for _ in range(3 * k + 6):
        state = (tuple(sorted(lower)), tuple(sorted(upper)))
        if state in visited_states:
            break
        visited_states.add(state)

        u_cand = [0.0] * k
        for i in upper:
            u_cand[i] = 1.0
        if free:
            H_ff = [[H[r][c] for c in free] for r in free]
            rhs_f = [g[r] - sum(H[r][j] for j in upper) for r in free]
            sol_f = _solve_linear_system(H_ff, rhs_f)
            if sol_f is None:
                break
            for idx, r in enumerate(free):
                u_cand[r] = sol_f[idx]

            # Check primal feasibility of free variables
            worst_i = -1
            worst_viol = 1e-10
            worst_bound = 0
            for r in free:
                if u_cand[r] < -worst_viol:
                    worst_viol = -u_cand[r]
                    worst_i = r
                    worst_bound = 0
                elif u_cand[r] > 1.0 + worst_viol:
                    worst_viol = u_cand[r] - 1.0
                    worst_i = r
                    worst_bound = 1
            if worst_i >= 0:
                free.remove(worst_i)
                if worst_bound == 0:
                    lower.add(worst_i)
                else:
                    upper.add(worst_i)
                continue

        u_cand = [max(0.0, min(1.0, val)) for val in u_cand]
        obj_cand = _quad_obj(H, g, u_cand)
        if obj_cand <= best_obj + 1e-15:
            best_obj = obj_cand
            best_u = u_cand

        grad = [sum(H[i][j] * u_cand[j] for j in range(k)) - g[i] for i in range(k)]
        dual_i = -1
        dual_viol = 1e-8
        dual_from = ""
        for i in lower:
            if grad[i] < -dual_viol:
                dual_viol = -grad[i]
                dual_i = i
                dual_from = "lower"
        for i in upper:
            if grad[i] > dual_viol:
                dual_viol = grad[i]
                dual_i = i
                dual_from = "upper"
        if dual_i < 0:
            break
        if dual_from == "lower":
            lower.remove(dual_i)
        else:
            upper.remove(dual_i)
        free.append(dual_i)
        free.sort()

    return best_u


def solve_frame_allocation(
    thrusters: Sequence[ThrusterSpec],
    force_req_n: Sequence[float],
    torque_req_nm: Sequence[float],
    *,
    reg_eps: float = 1e-7,
) -> Dict[str, Any]:
    """Solve non-negative bounded thrust allocation u in [0, 1]^K for one sample.

    Minimizes normalized wrench residual ||W_r (A u - w_req)||^2 + reg_eps * effort(u).
    """
    specs = parse_thrusters(thrusters)
    k = len(specs)
    w_req = [
        float(force_req_n[0]),
        float(force_req_n[1]),
        float(force_req_n[2]),
        float(torque_req_nm[0]),
        float(torque_req_nm[1]),
        float(torque_req_nm[2]),
    ]
    if not all(math.isfinite(x) for x in w_req):
        raise ValueError(f"Non-finite wrench request: {w_req}")
    if len({sp.name for sp in specs}) != k:
        seen: set[str] = set()
        for sp in specs:
            if sp.name in seen:
                raise ValueError(f"Duplicate thruster name '{sp.name}'; all thruster names must be unique.")
            seen.add(sp.name)

    # Build 6 x K effectiveness matrix A_raw
    A_raw = [[0.0] * k for _ in range(6)]
    f_max = [sp.max_force_n for sp in specs]
    for col, sp in enumerate(specs):
        f_col = sp.force_unit_n()
        t_col = sp.torque_unit_nm()
        A_raw[0][col], A_raw[1][col], A_raw[2][col] = f_col
        A_raw[3][col], A_raw[4][col], A_raw[5][col] = t_col

    f_cap_sum = max(1.0, sum(f_max))
    t_cap_sum = max(1.0, sum(_v_norm((A_raw[3][c], A_raw[4][c], A_raw[5][c])) for c in range(k)))
    f_floor = max(1.0, 1e-4 * f_cap_sum)
    t_floor = max(1.0, 1e-4 * t_cap_sum)

    if max(abs(x) for x in w_req) < 1e-12:
        u = [0.0] * k
    else:
        row_scales = [
            max(1.0, sum(abs(A_raw[r][c]) for c in range(k)))
            for r in range(6)
        ]
        A = [[A_raw[r][c] / row_scales[r] for c in range(k)] for r in range(6)]
        b_vec = [w_req[r] / row_scales[r] for r in range(6)]

        f_ref = max(1.0, f_cap_sum / max(1, k))
        kind_q_mult = {"rcs_trans": 1e-4, "main": 10.0, "rcs_rot": 1.0}
        kind_c_lin = {"rcs_trans": 0.0, "main": 0.0, "rcs_rot": 1e-8}
        q_diag = [
            max(
                reg_eps * 1e-5,
                reg_eps * kind_q_mult[specs[c].kind] * specs[c].weight * ((f_max[c] / f_ref) ** 2),
            )
            for c in range(k)
        ]

        H = [[0.0] * k for _ in range(k)]
        for i in range(k):
            H[i][i] = q_diag[i]
            for j in range(i, k):
                val = sum(A[r][i] * A[r][j] for r in range(6))
                H[i][j] += val
                if i != j:
                    H[j][i] += val
        g = [
            sum(A[r][i] * b_vec[r] for r in range(6)) - kind_c_lin[specs[i].kind] * specs[i].weight
            for i in range(k)
        ]
        u = _solve_box_qp(H, g)

    # Compute allocated wrench & residuals in physical units
    w_alloc = [
        sum(A_raw[r][c] * u[c] for c in range(k))
        for r in range(6)
    ]
    f_req_v = (w_req[0], w_req[1], w_req[2])
    t_req_v = (w_req[3], w_req[4], w_req[5])
    f_alloc_v = (w_alloc[0], w_alloc[1], w_alloc[2])
    t_alloc_v = (w_alloc[3], w_alloc[4], w_alloc[5])

    f_err = _v_norm(_v_sub(f_alloc_v, f_req_v))
    t_err = _v_norm(_v_sub(t_alloc_v, t_req_v))
    f_rel = f_err / max(_v_norm(f_req_v), f_floor)
    t_rel = t_err / max(_v_norm(t_req_v), t_floor)
    w_rel = max(f_rel, t_rel)

    # Track translational-RCS parasitic torque (rcs_trans group)
    trans_force = [0.0, 0.0, 0.0]
    trans_torque = [0.0, 0.0, 0.0]
    for c, sp in enumerate(specs):
        if sp.kind == "rcs_trans":
            for axis in range(3):
                trans_force[axis] += A_raw[axis][c] * u[c]
                trans_torque[axis] += A_raw[axis + 3][c] * u[c]
    trans_f_norm = _v_norm(tuple(trans_force))
    trans_t_norm = _v_norm(tuple(trans_torque))
    trans_lever_m = (trans_t_norm / trans_f_norm) if trans_f_norm > 10.0 else 0.0

    return {
        "u": {specs[c].name: round(u[c], 6) for c in range(k)},
        "force_req_n": list(f_req_v),
        "force_alloc_n": list(f_alloc_v),
        "torque_req_nm": list(t_req_v),
        "torque_alloc_nm": list(t_alloc_v),
        "force_residual_rel": f_rel,
        "torque_residual_rel": t_rel,
        "wrench_residual_rel": w_rel,
        "rcs_trans_force_n": trans_f_norm,
        "rcs_trans_torque_nm": trans_t_norm,
        "rcs_trans_effective_arm_m": trans_lever_m,
    }


def solve_trajectory_thrusters(
    positions: Sequence[Sequence[float]],
    quats_wxyz: Sequence[Sequence[float]],
    mass_kg: float,
    inertia_kgm2: Any,
    thrusters: Optional[Sequence[ThrusterSpec]] = None,
    *,
    times_s: Optional[Sequence[float]] = None,
    fps: float = 24.0,
    frames: Optional[Sequence[int]] = None,
    gravity_world: Vec3 = (0.0, 0.0, 0.0),
    reg_eps: float = 1e-7,
) -> Dict[str, Any]:
    """Solve 6-DoF inverse dynamics & per-frame thruster allocation across a trajectory."""
    n = len(positions)
    if n < 3:
        raise ValueError(f"Trajectory requires >= 3 samples, got {n}.")
    if not math.isfinite(mass_kg) or mass_kg <= 0.0:
        raise ValueError(f"mass_kg must be finite and > 0, got {mass_kg}.")
    if times_s is None:
        if not math.isfinite(fps) or fps <= 0.0:
            raise ValueError(f"fps must be finite and > 0, got {fps}.")
        if frames is not None:
            ts = [float(f) / float(fps) for f in frames]
        else:
            ts = [float(i) / float(fps) for i in range(n)]
    else:
        ts = [float(t) for t in times_s]
    if len(ts) != n or any(not math.isfinite(t) for t in ts) or any(ts[i + 1] - ts[i] <= 1e-9 for i in range(n - 1)):
        raise ValueError("times_s must have length n, be finite, and strictly increasing.")
    for idx_p, (pos_v, q_v) in enumerate(zip(positions, quats_wxyz)):
        if len(pos_v) != 3 or not all(math.isfinite(float(c)) for c in pos_v):
            raise ValueError(f"Non-finite position at sample {idx_p}: {pos_v}")
        if len(q_v) != 4 or not all(math.isfinite(float(c)) for c in q_v):
            raise ValueError(f"Non-finite quaternion at sample {idx_p}: {q_v}")
    frame_nums = [int(f) for f in frames] if frames is not None else list(range(1, n + 1))

    specs = parse_thrusters(thrusters) if thrusters is not None else fly_by_wire_fighter_preset(mass_kg)
    inertia_mat = _normalize_inertia(inertia_kgm2)
    kin = compute_body_kinematics(positions, quats_wxyz, ts, gravity_world=gravity_world)

    frame_records: List[Dict[str, Any]] = []
    max_wrench_rel = 0.0
    max_force_rel = 0.0
    max_torque_rel = 0.0
    sum_wrench_rel = 0.0
    max_trans_arm_m = 0.0

    for i in range(n):
        ab = kin["acc_body"][i]
        wb = kin["omega_body"][i]
        alp = kin["alpha_body"][i]

        f_req = _v_scale(ab, float(mass_kg))
        iw = _mat3_mul_vec(inertia_mat, wb)
        ialpha = _mat3_mul_vec(inertia_mat, alp)
        tau_req = _v_add(ialpha, _v_cross(wb, iw))

        sol = solve_frame_allocation(specs, f_req, tau_req, reg_eps=reg_eps)
        max_wrench_rel = max(max_wrench_rel, sol["wrench_residual_rel"])
        max_force_rel = max(max_force_rel, sol["force_residual_rel"])
        max_torque_rel = max(max_torque_rel, sol["torque_residual_rel"])
        sum_wrench_rel += sol["wrench_residual_rel"]
        max_trans_arm_m = max(max_trans_arm_m, sol["rcs_trans_effective_arm_m"])

        frame_records.append({
            "frame": frame_nums[i],
            "time_s": round(ts[i], 6),
            "pos": [float(positions[i][0]), float(positions[i][1]), float(positions[i][2])],
            "quat_wxyz": list(quat_normalize(quats_wxyz[i])),
            "acc_body_mps2": [round(ab[0], 6), round(ab[1], 6), round(ab[2], 6)],
            "omega_body_rad_s": [round(wb[0], 6), round(wb[1], 6), round(wb[2], 6)],
            "alpha_body_rad_s2": [round(alp[0], 6), round(alp[1], 6), round(alp[2], 6)],
            "force_req_n": [round(v, 3) for v in sol["force_req_n"]],
            "force_alloc_n": [round(v, 3) for v in sol["force_alloc_n"]],
            "torque_req_nm": [round(v, 3) for v in sol["torque_req_nm"]],
            "torque_alloc_nm": [round(v, 3) for v in sol["torque_alloc_nm"]],
            "force_residual_rel": round(sol["force_residual_rel"], 6),
            "torque_residual_rel": round(sol["torque_residual_rel"], 6),
            "wrench_residual_rel": round(sol["wrench_residual_rel"], 6),
            "rcs_trans_effective_arm_m": round(sol["rcs_trans_effective_arm_m"], 6),
            "thruster_u": sol["u"],
        })

    return {
        "mass_kg": float(mass_kg),
        "inertia_kgm2": inertia_kgm2,
        "thrusters": [sp.to_dict() for sp in specs],
        "summary": {
            "samples": n,
            "max_force_residual_rel": round(max_force_rel, 6),
            "max_torque_residual_rel": round(max_torque_rel, 6),
            "max_wrench_residual_rel": round(max_wrench_rel, 6),
            "max_wrench_residual_pct": round(100.0 * max_wrench_rel, 4),
            "mean_wrench_residual_rel": round(sum_wrench_rel / n, 6),
            "max_rcs_trans_effective_arm_m": round(max_trans_arm_m, 6),
            "residual_pass_2pct": max_wrench_rel < 0.02,
        },
        "frames": frame_records,
    }


def _main() -> int:
    parser = argparse.ArgumentParser(description="6-DoF Newtonian Rigid-Body Thruster Allocation Solver")
    parser.add_argument("--input", type=Path, help="Input trajectory JSON (positions, quats_wxyz, mass_kg, inertia_kgm2)")
    parser.add_argument("--json-out", type=Path, help="Optional output allocation JSON path")
    parser.add_argument("--residual-limit", type=float, default=0.02, help="Fail exit if max residual exceeds limit")
    args = parser.parse_args()

    if not args.input:
        raise SystemExit("Provide --input <trajectory.json>.")

    payload = json.loads(args.input.read_text(encoding="utf-8"))
    if "frames" in payload and isinstance(payload["frames"], list):
        f_list = payload["frames"]
        positions = [f["pos"] for f in f_list]
        quats = [f["quat_wxyz"] for f in f_list]
        frames = [int(f.get("frame", idx + 1)) for idx, f in enumerate(f_list)]
        has_t = [f.get("time_s") is not None for f in f_list]
        if any(has_t) and not all(has_t):
            raise ValueError(
                "Partial time_s specification across frames; provide time_s on every frame or omit it completely."
            )
        times_s = [float(f["time_s"]) for f in f_list] if all(has_t) and f_list else None
    else:
        positions = payload["positions"]
        quats = payload["quats_wxyz"]
        frames = payload.get("frames_idx")
        raw_times = payload.get("times_s")
        if raw_times is not None and any(t is None for t in raw_times):
            raise ValueError("times_s cannot contain null/None entries.")
        times_s = raw_times

    mass_kg = float(payload.get("mass_kg", 12000.0))
    inertia = payload.get("inertia_kgm2", [55000.0, 18000.0, 65000.0])
    thrusters = parse_thrusters(payload["thrusters"]) if "thrusters" in payload else fly_by_wire_fighter_preset(mass_kg)
    fps = float(payload.get("fps", 24.0))

    result = solve_trajectory_thrusters(
        positions,
        quats,
        mass_kg,
        inertia,
        thrusters,
        times_s=times_s,
        fps=fps,
        frames=frames,
    )
    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(text + "\n", encoding="utf-8")
    print(json.dumps(result["summary"], ensure_ascii=False, indent=2))
    return 0 if result["summary"]["max_wrench_residual_rel"] <= args.residual_limit else 1


if __name__ == "__main__":
    raise SystemExit(_main())
