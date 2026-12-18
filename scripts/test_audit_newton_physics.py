"""Unit and CLI tests for audit_newton_physics.py."""
from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

import audit_newton_physics as anp  # noqa: E402
import thruster_solver as ts  # noqa: E402


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v]


def build_good_telemetry() -> dict:
    """Construct a physically compliant sci-fi engagement:
    - Fighter (liquid-G cockpit) smoothly accelerates on throttle=0.88, coasts on throttle=0.12,
      then executes a smooth Quintic/cosine bank-to-turn pull-up peaking ~10.2 G (<= 12.5 G).
    - Capital ship burns smoothly at ~0.41 G (<= 2.0 G).
    - Rocket launches from exact muzzle world pos, target is 11.3 deg ahead (<= 20 deg),
      inherits craft velocity, rotates tangentially with curved guided path (crab angle < 0.5 deg),
      hits outer armor facing normal (err=0.05 m), triggers explosion.
    - Zero-G OpenVDB domain has gravity=0, buoyancy=0; clearance >= 15 m; F1 In Medias Res >= 6.
    """
    fps = 24.0
    dt = 1.0 / fps
    craft_frames = []
    p = [0.0, 0.0, 0.0]
    v = [0.0, 80.0, 0.0]

    for i in range(60):
        t = i * dt
        if i < 20:
            # Smooth forward burn ~25 m/s^2 (2.55 G)
            a = [0.0, 25.0 * math.sin(math.pi * i / 19.0), 0.0]
            throttle = 0.15 + 0.75 * math.sin(math.pi * i / 19.0)
        elif i < 36:
            # Coasting in vacuum: zero main thrust, throttle drops to idle 0.12
            a = [0.0, 0.0, 0.0]
            throttle = 0.12
        else:
            # Smooth C2 pull-up + slight bank turn peaking ~10.2 G (100 m/s^2)
            u = (i - 36) / 23.0
            bell = 0.5 * (1.0 - math.cos(2.0 * math.pi * u))
            a = [20.0 * bell, 10.0 * bell, 97.0 * bell]
            throttle = 0.25 + 0.65 * bell

        v_norm = math.sqrt(sum(c * c for c in v))
        fwd = _unit(v) if v_norm > 1e-6 else [0.0, 1.0, 0.0]
        craft_frames.append({
            "frame": i + 1,
            "pos": list(p),
            "forward": fwd,
            "throttle": round(throttle, 4),
            "retro_active": False,
        })
        p = [p[k] + v[k] * dt + 0.5 * a[k] * dt * dt for k in range(3)]
        v = [v[k] + a[k] * dt for k in range(3)]

    # Capital ship gentle 0.41 G burn
    cap_frames = []
    for i in range(30):
        t = i * dt
        cap_frames.append({
            "frame": i + 1,
            "pos": [500.0, 1200.0 + 2.0 * t * t, 200.0],
            "forward": [0.0, 1.0, 0.0],
            "throttle": 0.45,
        })

    # Launch rocket at frame 25 (index 24, coasting forward +Y at ~111.7 m/s)
    f_launch = craft_frames[24]
    muzzle = [f_launch["pos"][0] + 2.5, f_launch["pos"][1], f_launch["pos"][2] - 0.8]
    # Target 300 m ahead (+Y), 60 m up (+Z) -> atan(60/300) = 11.31 deg <= 20 deg
    target_hit = [muzzle[0], muzzle[1] + 300.0, muzzle[2] + 60.0]

    # Cubic Hermite rocket path inheriting craft speed (~112 m/s) + 40 m/s rail boost -> hits in 24 frames (1.0s)
    p0 = muzzle
    p1 = target_hit
    v0 = [0.0, 152.0, 0.0]
    v1 = [0.0, 380.0, 140.0]
    rocket_traj = []
    n_steps = 25
    T = (n_steps - 1) * dt
    for j in range(n_steps):
        u = j / (n_steps - 1)
        h00 = 2 * u**3 - 3 * u**2 + 1
        h10 = u**3 - 2 * u**2 + u
        h01 = -2 * u**3 + 3 * u**2
        h11 = u**3 - u**2
        dh00 = (6 * u**2 - 6 * u) / T
        dh10 = (3 * u**2 - 4 * u + 1) / T
        dh01 = (-6 * u**2 + 6 * u) / T
        dh11 = (3 * u**2 - 2 * u) / T
        pos = [h00 * p0[k] + h10 * T * v0[k] + h01 * p1[k] + h11 * T * v1[k] for k in range(3)]
        vel_t = [dh00 * p0[k] + dh10 * T * v0[k] + dh01 * p1[k] + dh11 * T * v1[k] for k in range(3)]
        rocket_traj.append({
            "frame": 25 + j,
            "pos": pos,
            "forward": _unit(vel_t),
        })

    return {
        "meta": {"fps": fps, "forward_axis": "+Y"},
        "crafts": [
            {"name": "Eagle_1", "class": "fighter_liquid_g", "frames": craft_frames},
            {"name": "SD_Liberty", "class": "capital_ship", "frames": cap_frames},
        ],
        "ordnance": [
            {
                "id": "Rocket_R1",
                "weapon_type": "rocket",
                "shooter": "Eagle_1",
                "launch_frame": 25,
                "muzzle_world_at_launch": muzzle,
                "target_hit_pos": target_hit,
                "impact_surface_error_m": 0.05,
                "target_surface_normal": [0.0, -0.95, -0.31],
                "explosion_triggered": True,
                "trajectory": rocket_traj,
            }
        ],
        "clearances": [
            {"pair": ["Eagle_1", "Siege_Cruiser"], "frame": 45, "min_distance_m": 18.5, "required_clearance_m": 15.0}
        ],
        "zerog_vfx": [
            {"name": "vdb_hull_impact", "gravity_weight": 0.0, "buoyancy_density": 0.0, "buoyancy_heat": 0.0}
        ],
        "symmetry_checks": [
            {"name": "Siege_Cruiser_Hull", "max_gap_m": 0.04, "tolerance_m": 0.25}
        ],
        "opening_state": {
            "frame": 1,
            "active_projectiles": 8,
            "factions_firing": ["SuperEarth", "Automaton"],
            "preexisting_impacts": 2,
        },
    }


class TestAuditNewtonPhysics(unittest.TestCase):
    def test_compliant_good_case_passes(self):
        report = anp.run_audit(build_good_telemetry())
        self.assertEqual(report["status"], "PASS", msg=json.dumps(report, indent=2))
        self.assertEqual(report["violation_count"], 0)
        self.assertLessEqual(report["crafts"]["Eagle_1"]["max_g"], 12.5)
        self.assertLess(report["ordnance"]["max_crab_angle_deg"], 1.5)

    def test_bad_case_82g_wall_brake_fails(self):
        data = build_good_telemetry()
        # Inject an 82 G sudden wall-brake deceleration (397 m/s -> 70.5 m/s in ~0.40s)
        dt = 1.0 / 24.0
        bad_frames = []
        y = 0.0
        for i in range(25):
            if i < 10:
                speed = 397.0
            elif i < 20:
                # Drop 326.5 m/s over 10 frames (~0.417 s => ~80.0 G; drop over 9 frames => ~88.8 G)
                speed = 397.0 - (397.0 - 70.5) * ((i - 9) / 9.0)
            else:
                speed = 70.5
            bad_frames.append({
                "frame": i + 1,
                "pos": [0.0, y, 0.0],
                "forward": [0.0, 1.0, 0.0],
                "throttle": 0.1,
                "retro_active": True,
            })
            y += speed * dt
        data["crafts"] = [{"name": "Eagle_2_Bad", "class": "fighter_liquid_g", "frames": bad_frames}]
        data["ordnance"] = []

        report = anp.run_audit(data)
        self.assertEqual(report["status"], "FAIL")
        codes = {v["code"] for v in report["violations"]}
        self.assertIn("MAX_G_EXCEEDED", codes)
        self.assertIn("JERK_DISCONTINUITY", codes)
        self.assertGreater(report["crafts"]["Eagle_2_Bad"]["max_g"], 75.0)

    def test_bad_case_93pct_throttle_retrograde_decel_fails(self):
        data = build_good_telemetry()
        # High throttle (0.93) while decelerating from 52 m/s to 28 m/s in vacuum
        dt = 1.0 / 24.0
        bad_frames = []
        y = 0.0
        for i in range(40):
            speed = 52.0 - 24.0 * (i / 39.0)
            bad_frames.append({
                "frame": i + 1,
                "pos": [0.0, y, 0.0],
                "forward": [0.0, 1.0, 0.0],
                "throttle": 0.93,
                "retro_active": False,
            })
            y += speed * dt
        data["crafts"] = [{"name": "Eagle_Throttle_Bad", "class": "fighter_liquid_g", "frames": bad_frames}]
        data["ordnance"] = []

        report = anp.run_audit(data)
        self.assertEqual(report["status"], "FAIL")
        codes = {v["code"] for v in report["violations"]}
        self.assertIn("THROTTLE_CAUSALITY_VIOLATION", codes)

    def test_bad_case_106deg_backward_shot_fails(self):
        data = build_good_telemetry()
        # Place target behind and slightly left/above shooter (~106 deg off +Y nose)
        muzzle = data["ordnance"][0]["muzzle_world_at_launch"]
        ang_rad = math.radians(106.0)
        dist = 250.0
        data["ordnance"][0]["target_hit_pos"] = [
            muzzle[0] + dist * math.sin(ang_rad),
            muzzle[1] + dist * math.cos(ang_rad),
            muzzle[2],
        ]

        report = anp.run_audit(data)
        self.assertEqual(report["status"], "FAIL")
        codes = {v["code"] for v in report["violations"]}
        self.assertIn("FIRING_CONE_VIOLATION", codes)
        self.assertGreater(report["ordnance"]["max_cone_angle_deg"], 100.0)

    def test_bad_case_crab_walking_ordnance_fails(self):
        data = build_good_telemetry()
        # Hardcode constant direction vector along +Y while rocket actually curves upward in +Z
        for pt in data["ordnance"][0]["trajectory"]:
            pt["forward"] = [0.0, 1.0, 0.0]

        report = anp.run_audit(data)
        self.assertEqual(report["status"], "FAIL")
        codes = {v["code"] for v in report["violations"]}
        self.assertIn("CRAB_WALKING_DETECTED", codes)
        self.assertGreater(report["ordnance"]["max_crab_angle_deg"], 10.0)

    def test_bad_case_swallowed_explosion_and_buried_hit_and_zerog_fail(self):
        data = build_good_telemetry()
        data["ordnance"][0]["explosion_triggered"] = False
        data["ordnance"][0]["impact_surface_error_m"] = 4.2
        data["ordnance"][0]["trajectory"][0]["pos"][0] += 0.85
        data["zerog_vfx"][0]["buoyancy_heat"] = 1.0
        data["clearances"][0]["min_distance_m"] = 0.1
        data["symmetry_checks"][0]["max_gap_m"] = 1.4
        data["opening_state"]["active_projectiles"] = 0

        report = anp.run_audit(data)
        self.assertEqual(report["status"], "FAIL")
        codes = {v["code"] for v in report["violations"]}
        for expected in (
            "MUZZLE_OFFSET_EXCEEDED",
            "IMPACT_SURFACE_MISSED",
            "MISSING_EXPLOSION_VFX",
            "ZEROG_PARAMETER_VIOLATION",
            "CLEARANCE_PENETRATION",
            "ASYMMETRIC_HULL_GAP",
            "STAGED_OPENING_SILENCE",
        ):
            self.assertIn(expected, codes)

    def test_cli_exit_codes_good_and_bad(self):
        script = SCRIPT_DIR / "audit_newton_physics.py"
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            good_in = tmp_dir / "good.json"
            bad_in = tmp_dir / "bad.json"
            good_out = tmp_dir / "good_report.json"

            good_data = build_good_telemetry()
            bad_data = build_good_telemetry()
            for pt in bad_data["ordnance"][0]["trajectory"]:
                pt["forward"] = [0.0, 1.0, 0.0]

            good_in.write_text(json.dumps(good_data), encoding="utf-8")
            bad_in.write_text(json.dumps(bad_data), encoding="utf-8")

            p_good = subprocess.run(
                [sys.executable, str(script), "--input", str(good_in), "--json-out", str(good_out)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(p_good.returncode, 0, msg=p_good.stderr + p_good.stdout)
            self.assertEqual(json.loads(good_out.read_text(encoding="utf-8"))["status"], "PASS")

            p_bad = subprocess.run(
                [sys.executable, str(script), "--input", str(bad_in)],
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(p_bad.returncode, 0)
            self.assertEqual(json.loads(p_bad.stdout)["status"], "FAIL")

    def test_blender_scene_audit_good_and_bad(self):
        if not anp.DEFAULT_BLENDER_EXE.exists():
            self.skipTest("Blender executable not present on host")
        script = SCRIPT_DIR / "audit_newton_physics.py"
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            good_blend = tmp_dir / "good.blend"
            bad_blend = tmp_dir / "bad.blend"
            cfg_path = tmp_dir / "cfg.json"
            out_good = tmp_dir / "report_good.json"
            out_bad = tmp_dir / "report_bad.json"

            build_py = tmp_dir / "make_blends.py"
            build_py.write_text(
                """
import bpy, sys
from pathlib import Path

def build_scene(out_path: Path, make_bad: bool):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.fps = 24
    sc.frame_start = 1
    sc.frame_end = 20

    bpy.ops.mesh.primitive_cube_add(size=2.0, location=(0.0, 0.0, 0.0))
    fighter = bpy.context.active_object
    fighter.name = "Fighter"
    fighter["throttle"] = 0.85
    for f in range(1, 21):
        t = (f - 1) / 24.0
        fighter.location = (0.0, 10.0 * t + 10.0 * t * t, 0.0)
        fighter.keyframe_insert(data_path="location", frame=f)

    bpy.ops.mesh.primitive_cube_add(size=10.0, location=(0.0, 100.0, 0.0))
    hull = bpy.context.active_object
    hull.name = "TargetHull"
    if make_bad:
        # Delete +X face to simulate open right-side hatch asymmetry & set fluid buoyancy > 0
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.select_all(action="DESELECT")
        bpy.ops.object.mode_set(mode="OBJECT")
        for p in hull.data.polygons:
            if p.normal.x > 0.9:
                p.select = True
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.delete(type="FACE")
        bpy.ops.object.mode_set(mode="OBJECT")

    bpy.ops.mesh.primitive_cube_add(size=4.0, location=(0.0, 50.0, 0.0))
    vdb = bpy.context.active_object
    vdb.name = "ZeroGDomain"
    mod = vdb.modifiers.new("Fluid", "FLUID")
    mod.fluid_type = "DOMAIN"
    ds = mod.domain_settings
    if make_bad:
        ds.effector_weights.gravity = 1.0
        ds.alpha = 1.0
        ds.beta = 1.0
    else:
        ds.effector_weights.gravity = 0.0
        ds.alpha = 0.0
        ds.beta = 0.0

    bpy.ops.wm.save_as_mainfile(filepath=str(out_path))

out_dir = Path(sys.argv[sys.argv.index("--") + 1])
build_scene(out_dir / "good.blend", make_bad=False)
build_scene(out_dir / "bad.blend", make_bad=True)
""",
                encoding="utf-8",
            )
            mk = subprocess.run(
                [
                    str(anp.DEFAULT_BLENDER_EXE),
                    "--background", "--factory-startup", "--disable-autoexec", "--python-exit-code", "1",
                    "--python", str(build_py), "--", str(tmp_dir),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(mk.returncode, 0, msg=mk.stdout + mk.stderr)

            cfg = {
                "frame_start": 1,
                "frame_end": 20,
                "crafts": [{"name": "Fighter", "class": "fighter", "throttle_prop": "throttle"}],
                "clearance_pairs": [{"a": "Fighter", "b": "TargetHull", "required_m": 5.0, "frames": [1, 10, 20]}],
                "symmetry_objects": [{"name": "TargetHull", "tolerance_m": 0.25}],
                "fluid_domains": ["ZeroGDomain"],
                "ordnance": [
                    {
                        "id": "Shell_1",
                        "weapon_type": "orbital_380",
                        "launch_origin": [0.0, 50.0, 0.0],
                        "target_object": "TargetHull",
                        "target_hit_pos": [0.0, 95.0, 0.0],
                        "impact_frame": 10,
                        "explosion_triggered": True,
                    }
                ],
            }
            cfg_path.write_text(json.dumps(cfg), encoding="utf-8")

            pg = subprocess.run(
                [sys.executable, str(script), "--blend", str(good_blend), "--config", str(cfg_path), "--json-out", str(out_good)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(pg.returncode, 0, msg=pg.stdout + pg.stderr)
            self.assertEqual(json.loads(out_good.read_text(encoding="utf-8"))["status"], "PASS")

            pb = subprocess.run(
                [sys.executable, str(script), "--blend", str(bad_blend), "--config", str(cfg_path), "--json-out", str(out_bad)],
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(pb.returncode, 0)
            bad_rep = json.loads(out_bad.read_text(encoding="utf-8"))
            self.assertEqual(bad_rep["status"], "FAIL")
            bad_codes = {v["code"] for v in bad_rep["violations"]}
            self.assertIn("ASYMMETRIC_HULL_GAP", bad_codes)
            self.assertIn("ZEROG_PARAMETER_VIOLATION", bad_codes)


def _integrate_fbw_trajectory(
    n_frames: int = 72,
    fps: float = 24.0,
    mass_kg: float = 12000.0,
    inertia_kgm2=(55000.0, 18000.0, 65000.0),
    time_scales=None,
    roll_start_s: float = 0.5,
    roll_dur_s: float = 0.8,
    roll_deg: float = 55.0,
    pull_g: float = 5.0,
    pull_start_s: float = 0.7,
    pull_dur_s: float = 1.6,
    forward_mps2: float = 12.0,
):
    """Integrate a smooth C3-roll + Fly-by-Wire centripetal pull-up trajectory with RK4."""
    if time_scales is None:
        times = [i / fps for i in range(n_frames)]
    else:
        times = [0.0]
        for i in range(1, n_frames):
            times.append(times[-1] + (1.0 / fps) * float(time_scales[i - 1]))

    def state_at(t: float):
        if t <= roll_start_s:
            phi = 0.0
        elif t >= roll_start_s + roll_dur_s:
            phi = math.radians(roll_deg)
        else:
            u = (t - roll_start_s) / roll_dur_s
            phi = math.radians(roll_deg) * ts.c3_smoothstep(u)
        q = ts.quat_from_axis_angle((0.0, 1.0, 0.0), phi)

        if pull_start_s < t < pull_start_s + pull_dur_s:
            u_p = (t - pull_start_s) / pull_dur_s
            bell = 0.5 * (1.0 - math.cos(2.0 * math.pi * u_p))
            az = pull_g * ts.G_STD * bell
        else:
            az = 0.0
        a_b = (0.0, forward_mps2, az)
        return q, ts.quat_rotate_vec(q, a_b)

    positions, quats = [], []
    p = [0.0, 0.0, 0.0]
    v = [0.0, 120.0, 0.0]
    for i in range(n_frames):
        t = times[i]
        q, _ = state_at(t)
        positions.append(list(p))
        quats.append(list(q))
        if i < n_frames - 1:
            dt = times[i + 1] - t
            _, a1 = state_at(t)
            _, a2 = state_at(t + 0.5 * dt)
            _, a4 = state_at(t + dt)
            k1p, k1v = v, a1
            k2p = [v[k] + 0.5 * dt * k1v[k] for k in range(3)]
            k3p = [v[k] + 0.5 * dt * a2[k] for k in range(3)]
            k4p = [v[k] + dt * a2[k] for k in range(3)]
            p = [p[k] + (dt / 6.0) * (k1p[k] + 2 * k2p[k] + 2 * k3p[k] + k4p[k]) for k in range(3)]
            v = [v[k] + (dt / 6.0) * (k1v[k] + 4 * a2[k] + a4[k]) for k in range(3)]

    thrusters = ts.fly_by_wire_fighter_preset(mass_kg)
    solved = ts.solve_trajectory_thrusters(
        positions,
        quats,
        mass_kg,
        inertia_kgm2,
        thrusters,
        times_s=times,
        fps=fps,
    )
    return solved, thrusters, times


class TestThrusterSolver(unittest.TestCase):
    def test_fly_by_wire_c3_roll_and_centripetal_pullup_passes(self):
        solved, _, _ = _integrate_fbw_trajectory()
        summary = solved["summary"]
        self.assertTrue(summary["residual_pass_2pct"])
        self.assertLess(summary["max_wrench_residual_rel"], 0.005)
        self.assertEqual(summary["max_rcs_trans_effective_arm_m"], 0.0)

        # Verify steady cruise (early & late frames with zero angular accel) keeps attitude RCS off
        for fr in solved["frames"]:
            alpha_y = fr["alpha_body_rad_s2"][1]
            alpha_norm = math.sqrt(sum(c * c for c in fr["alpha_body_rad_s2"]))
            u = fr["thruster_u"]
            if alpha_y > 0.2:
                self.assertGreater(u["RCS_Port_Bot"], 0.005)
                self.assertGreater(u["RCS_Starboard_Top"], 0.005)
                self.assertLess(u["RCS_Port_Top"], 0.005)
                self.assertLess(u["RCS_Starboard_Bot"], 0.005)
            elif alpha_y < -0.2:
                self.assertGreater(u["RCS_Port_Top"], 0.005)
                self.assertGreater(u["RCS_Starboard_Bot"], 0.005)
                self.assertLess(u["RCS_Port_Bot"], 0.005)
                self.assertLess(u["RCS_Starboard_Top"], 0.005)
            if alpha_norm < 0.01 and abs(fr["omega_body_rad_s"][1]) < 0.01:
                for rot_name in ("RCS_Port_Top", "RCS_Port_Bot", "RCS_Starboard_Top", "RCS_Starboard_Bot"):
                    self.assertLess(u[rot_name], 0.002)

    def test_non_uniform_time_ramp_slowmo_preserves_physics(self):
        # Smooth time-ramp dipping to 0.30x slow-motion in the middle
        n = 60
        scales = []
        for i in range(n - 1):
            u = i / (n - 2)
            s = 1.0 - 0.70 * (0.5 * (1.0 - math.cos(2.0 * math.pi * u)))
            scales.append(s)
        solved, _, _ = _integrate_fbw_trajectory(
            n_frames=n,
            time_scales=scales,
            roll_start_s=0.35,
            roll_dur_s=0.6,
            pull_start_s=0.4,
            pull_dur_s=1.0,
        )
        self.assertTrue(solved["summary"]["residual_pass_2pct"])
        self.assertLess(solved["summary"]["max_wrench_residual_rel"], 0.01)
        self.assertEqual(solved["summary"]["max_rcs_trans_effective_arm_m"], 0.0)

    def test_yaw_pitch_and_cli_exit_codes(self):
        mass = 12000.0
        thrusters = ts.fly_by_wire_fighter_preset(mass)
        s_pitch = ts.solve_frame_allocation(thrusters, (0.0, 100000.0, 400000.0), (90000.0, 0.0, 0.0))
        self.assertLess(s_pitch["wrench_residual_rel"], 1e-3)
        self.assertGreater(s_pitch["u"]["RCS_Aft_Pitch_Top"], 0.05)
        self.assertGreater(s_pitch["u"]["RCS_Ventral_CoM"], 0.1)

        s_yaw = ts.solve_frame_allocation(thrusters, (0.0, 100000.0, 0.0), (0.0, 0.0, 75000.0))
        self.assertLess(s_yaw["wrench_residual_rel"], 1e-3)
        self.assertGreater(s_yaw["u"]["RCS_Keel_Left"], 0.05)

        # Saturation graceful handling (unachievable 100 MN request)
        s_sat = ts.solve_frame_allocation(thrusters, (0.0, 1e8, 0.0), (0.0, 0.0, 0.0))
        self.assertEqual(s_sat["u"]["Main_L"], 1.0)
        self.assertEqual(s_sat["u"]["Main_R"], 1.0)
        self.assertGreater(s_sat["wrench_residual_rel"], 0.5)

        # CLI check
        solver_script = SCRIPT_DIR / "thruster_solver.py"
        solved, _, _ = _integrate_fbw_trajectory(n_frames=30)
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            inp = tmp_dir / "traj.json"
            outp = tmp_dir / "alloc.json"
            inp.write_text(json.dumps({
                "fps": 24.0,
                "mass_kg": solved["mass_kg"],
                "inertia_kgm2": solved["inertia_kgm2"],
                "frames": [
                    {"frame": f["frame"], "time_s": f["time_s"], "pos": f["pos"], "quat_wxyz": f["quat_wxyz"]}
                    for f in solved["frames"]
                ],
            }), encoding="utf-8")
            proc = subprocess.run(
                [sys.executable, str(solver_script), "--input", str(inp), "--json-out", str(outp)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(proc.returncode, 0, msg=proc.stdout + proc.stderr)
            self.assertTrue(json.loads(outp.read_text(encoding="utf-8"))["summary"]["residual_pass_2pct"])


class TestNewHardGateAudits(unittest.TestCase):
    def _build_craft_from_solved(self, solved: dict, name: str = "Eagle_1") -> dict:
        frames = []
        for fr in solved["frames"]:
            u = fr["thruster_u"]
            throttle = min(1.0, max(0.05, 0.5 * (u["Main_L"] + u["Main_R"])))
            frames.append({
                "frame": fr["frame"],
                "time_s": fr["time_s"],
                "pos": fr["pos"],
                "quat_wxyz": fr["quat_wxyz"],
                "throttle": round(throttle, 4),
                "retro_active": False,
                "thruster_u": u,
            })
        return {
            "name": name,
            "class": "fighter_liquid_g",
            "mass_kg": solved["mass_kg"],
            "inertia_kgm2": solved["inertia_kgm2"],
            "thrusters": solved["thrusters"],
            "frames": frames,
        }

    def test_thruster_allocation_good_case_passes(self):
        solved, _, _ = _integrate_fbw_trajectory()
        data = build_good_telemetry()
        data["crafts"] = [self._build_craft_from_solved(solved, "Eagle_1")]
        data["ordnance"] = []
        report = anp.run_audit(data)
        self.assertEqual(report["status"], "PASS", msg=json.dumps(report, indent=2))
        self.assertEqual(report["thruster_allocation"]["crafts_checked"], 1)
        self.assertLess(report["thruster_allocation"]["max_wrench_residual_rel"], 0.02)
        self.assertEqual(report["thruster_allocation"]["roll_desync_frames"], 0)
        self.assertEqual(report["thruster_allocation"]["max_rcs_trans_effective_arm_m"], 0.0)

    def test_thruster_allocation_bad_residual_roll_desync_and_idle_lit_fail(self):
        solved, _, _ = _integrate_fbw_trajectory()
        data = build_good_telemetry()
        craft = self._build_craft_from_solved(solved, "Eagle_Desync")
        # 1) Turn off roll RCS during peak positive roll acceleration -> ROLL_RCS_DESYNC + RESIDUAL
        for fr in craft["frames"]:
            if 15 <= fr["frame"] <= 22:
                fr["thruster_u"]["RCS_Port_Bot"] = 0.0
                fr["thruster_u"]["RCS_Starboard_Top"] = 0.0
        # 2) Leave attitude RCS lit during steady flat frame 2 -> ATTITUDE_RCS_NOT_EXTINGUISHED
        craft["frames"][1]["thruster_u"]["RCS_Port_Top"] = 0.35

        data["crafts"] = [craft]
        data["ordnance"] = []
        report = anp.run_audit(data)
        self.assertEqual(report["status"], "FAIL")
        codes = {v["code"] for v in report["violations"]}
        self.assertIn("THRUSTER_RESIDUAL_EXCEEDED", codes)
        self.assertIn("ROLL_RCS_DESYNC", codes)
        self.assertIn("ATTITUDE_RCS_NOT_EXTINGUISHED", codes)

    def test_thruster_allocation_ventral_parasitic_torque_fails(self):
        solved, _, _ = _integrate_fbw_trajectory()
        data = build_good_telemetry()
        craft = self._build_craft_from_solved(solved, "Eagle_OffCenterVentral")
        # Offset RCS_Ventral_CoM 2.5 m behind CoM so it creates massive parasitic pitch moment
        for sp in craft["thrusters"]:
            if sp["name"] == "RCS_Ventral_CoM":
                sp["pos_m"] = [0.0, -2.5, -0.7]
        data["crafts"] = [craft]
        data["ordnance"] = []
        report = anp.run_audit(data)
        self.assertEqual(report["status"], "FAIL")
        codes = {v["code"] for v in report["violations"]}
        self.assertIn("VENTRAL_RCS_PARASITIC_TORQUE", codes)

    def test_threat_triggered_evasion_good_and_bad(self):
        fps = 24.0
        dt = 1.0 / fps
        n_frames = 72
        # Steady straight cruise F1..F42, then smooth C3 bank+lateral pull evasion F43..F64, then return
        frames = []
        p = [0.0, 0.0, 0.0]
        v = [0.0, 120.0, 0.0]
        for i in range(n_frames):
            fnum = i + 1
            t = i * dt
            if 43 <= fnum <= 66:
                u = (fnum - 43) / 23.0
                bell = 0.5 * (1.0 - math.cos(2.0 * math.pi * u))
                phi = math.radians(48.0) * bell
                a = [32.0 * bell, 0.0, 12.0 * bell]
            else:
                phi = 0.0
                a = [0.0, 0.0, 0.0]
            q = ts.quat_from_axis_angle((0.0, 1.0, 0.0), phi)
            frames.append({
                "frame": fnum,
                "pos": list(p),
                "quat_wxyz": list(q),
                "throttle": 0.12,
                "retro_active": False,
            })
            p = [p[k] + v[k] * dt + 0.5 * a[k] * dt * dt for k in range(3)]
            v = [v[k] + a[k] * dt for k in range(3)]

        # Incoming red AA shell aimed directly at where the fighter WOULD be at F54 if it flew straight!
        f_ref = frames[41]  # frame 42
        p_straight_at_54 = [
            f_ref["pos"][k] + v[k] * ((54 - 42) * dt) if k == 1 else f_ref["pos"][k]
            for k in range(3)
        ]
        # Wait: at frame 42 velocity was still pure +Y 120 m/s
        p_straight_at_54 = [f_ref["pos"][0], f_ref["pos"][1] + 120.0 * (12 * dt), f_ref["pos"][2]]
        threat_traj = []
        for fnum in range(38, 60):
            tau = (fnum - 54) * dt
            threat_traj.append({
                "frame": fnum,
                "pos": [p_straight_at_54[0] + 2.0, p_straight_at_54[1] - 420.0 * tau, p_straight_at_54[2] + 1.0],
            })

        data_good = build_good_telemetry()
        data_good["crafts"] = [{"name": "Eagle_1", "class": "fighter_liquid_g", "frames": frames}]
        data_good["ordnance"] = []
        data_good["evasion_checks"] = [{
            "craft": "Eagle_1",
            "frame_range": [1, n_frames],
            "min_steady_fraction": 0.55,
            "min_threats_per_window": 1,
            "max_straight_miss_m": 20.0,
            "threats": [{"id": "AA_Red_01", "trajectory": threat_traj}],
        }]
        rep_good = anp.run_audit(data_good)
        self.assertEqual(rep_good["status"], "PASS", msg=json.dumps(rep_good, indent=2))
        self.assertGreaterEqual(rep_good["threat_triggered_evasion"]["maneuver_windows_checked"], 1)
        self.assertEqual(rep_good["threat_triggered_evasion"]["threatless_windows"], 0)

        # Bad case: dodging empty air (no incoming threats near straight-line path)
        data_bad = json.loads(json.dumps(data_good))
        data_bad["evasion_checks"][0]["threats"] = []
        rep_bad = anp.run_audit(data_bad)
        self.assertEqual(rep_bad["status"], "FAIL")
        self.assertIn("THREATLESS_EVASION_DETECTED", {v["code"] for v in rep_bad["violations"]})

    def test_muzzle_back_penetration_good_and_bad(self):
        # Good case: dynamically clipped A-10 autocannon streak s_tail = max(0, s_head - L_streak)
        data_good = build_good_telemetry()
        # Craft flying +Y at 100 m/s; nose muzzle is +8.0 m ahead of craft origin (safe local y >= 7.5 m)
        fps = 24.0
        dt = 1.0 / fps
        craft_frames = []
        for i in range(20):
            t = i * dt
            craft_frames.append({
                "frame": i + 1,
                "pos": [0.0, 100.0 * t, 0.0],
                "forward": [0.0, 1.0, 0.0],
                "throttle": 0.15,
            })
        data_good["crafts"] = [{"name": "Eagle_1", "class": "fighter_liquid_g", "frames": craft_frames}]

        muzzle_launch = [0.0, 8.0, 0.0]
        target_hit = [0.0, 308.0, 0.0]
        l_streak = 32.0
        v_shell = 800.0  # m/s
        traj_good = []
        for j in range(1, 9):
            fnum = 1 + j
            t_rel = j * dt
            s_head = v_shell * t_rel
            s_tail = max(0.0, s_head - l_streak)
            muzzle_now = [0.0, 100.0 * t_rel + 8.0, 0.0]
            # Clipped relative to moving craft muzzle so tail never back-penetrates into fuselage
            tail_y = max(muzzle_now[1], muzzle_launch[1] + s_tail)
            head_pos = [0.0, muzzle_launch[1] + s_head, 0.0]
            traj_good.append({
                "frame": fnum,
                "pos": head_pos,
                "forward": [0.0, 1.0, 0.0],
                "s_tail": round(tail_y - muzzle_now[1], 4),
                "tail_pos": [0.0, tail_y, 0.0],
                "muzzle_world": muzzle_now,
                "min_local_y": round(tail_y - 100.0 * t_rel, 4),
            })

        data_good["ordnance"] = [{
            "id": "GAU_Burst_01",
            "weapon_type": "autocannon",
            "shooter": "Eagle_1",
            "launch_frame": 2,
            "muzzle_world_at_launch": [0.0, 100.0 * dt + 8.0, 0.0],
            "target_hit_pos": target_hit,
            "impact_surface_error_m": 0.02,
            "target_surface_normal": [0.0, -1.0, 0.0],
            "min_safe_local_y": 7.5,
            "impact_frame": 10,
            "fx_first_frame": 10,
            "explosion_triggered": True,
            "trajectory": traj_good,
        }]
        # Adjust muzzle_world_at_launch vs traj_good[0] (frame 2) so muzzle offset is 0
        traj_good[0]["pos"] = [0.0, 100.0 * dt + 8.0, 0.0]
        data_good["muzzle_clips"] = [
            {"name": "Eagle_Flare_F2", "frame": 2, "min_local_y": 7.65, "min_safe_local_y": 7.5}
        ]
        rep_good = anp.run_audit(data_good)
        self.assertEqual(rep_good["status"], "PASS", msg=json.dumps(rep_good, indent=2))
        self.assertEqual(rep_good["muzzle_back_penetration"]["worst_penetration_m"], 0.0)

        # Bad case: unclipped -24 m tracer piercing behind muzzle into engines + flare poking into cockpit
        data_bad = json.loads(json.dumps(data_good))
        data_bad["ordnance"][0]["trajectory"][0]["s_tail"] = -16.0
        data_bad["ordnance"][0]["trajectory"][0]["min_local_y"] = -16.0
        data_bad["ordnance"][0]["trajectory"][0]["tail_pos"] = [0.0, -16.0, 0.0]
        data_bad["muzzle_clips"][0]["min_local_y"] = 3.2
        rep_bad = anp.run_audit(data_bad)
        self.assertEqual(rep_bad["status"], "FAIL")
        codes = {v["code"] for v in rep_bad["violations"]}
        self.assertIn("MUZZLE_BACK_PENETRATION", codes)
        self.assertGreater(rep_bad["muzzle_back_penetration"]["worst_penetration_m"], 10.0)

    def test_impact_causality_good_and_bad(self):
        data_good = build_good_telemetry()
        data_good["ordnance"][0]["impact_frame"] = 49
        data_good["ordnance"][0]["fx_first_frame"] = 49
        data_good["impact_events"] = [
            {"name": "Opening_Scar", "frame": 1, "preexisting": True},
            {"name": "Rocket_R1_Fireball", "frame": 49, "projectile_id": "Rocket_R1"},
            {"name": "Rocket_R1_Breach", "frame": 50, "projectile_id": "Rocket_R1"},
        ]
        rep_good = anp.run_audit(data_good)
        self.assertEqual(rep_good["status"], "PASS", msg=json.dumps(rep_good, indent=2))
        self.assertEqual(rep_good["impact_causality"]["premature_detonations"], 0)
        self.assertEqual(rep_good["impact_causality"]["unattributed_vfx"], 0)

        # Bad case 1: premature detonation 1 frame before impact (F48 < F49)
        data_bad_early = json.loads(json.dumps(data_good))
        data_bad_early["ordnance"][0]["fx_first_frame"] = 48
        data_bad_early["impact_events"][1]["frame"] = 48
        rep_early = anp.run_audit(data_bad_early)
        self.assertEqual(rep_early["status"], "FAIL")
        self.assertIn("PREMATURE_DETONATION", {v["code"] for v in rep_early["violations"]})

        # Bad case 2: unattributed ghost spark on hero ship without incoming projectile
        data_bad_ghost = json.loads(json.dumps(data_good))
        data_bad_ghost["impact_events"].append({"name": "Ghost_Hull_Sparks", "frame": 32})
        rep_ghost = anp.run_audit(data_bad_ghost)
        self.assertEqual(rep_ghost["status"], "FAIL")
        self.assertIn("UNATTRIBUTED_IMPACT_VFX", {v["code"] for v in rep_ghost["violations"]})

    def test_blender_muzzle_clip_and_thruster_props(self):
        if not anp.DEFAULT_BLENDER_EXE.exists():
            self.skipTest("Blender executable not present on host")
        script = SCRIPT_DIR / "audit_newton_physics.py"
        mass = 12000.0
        inertia = [55000.0, 18000.0, 65000.0]
        thrusters = ts.fly_by_wire_fighter_preset(mass)
        solved = ts.solve_trajectory_thrusters(
            [[0.0, 10.0 * (i / 24.0) + 12.0 * (i / 24.0) ** 2, 0.0] for i in range(15)],
            [[1.0, 0.0, 0.0, 0.0] for _ in range(15)],
            mass,
            inertia,
            thrusters,
            fps=24.0,
        )
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            good_blend = tmp_dir / "clip_good.blend"
            bad_blend = tmp_dir / "clip_bad.blend"
            cfg_path = tmp_dir / "clip_cfg.json"
            out_good = tmp_dir / "clip_good_rep.json"
            out_bad = tmp_dir / "clip_bad_rep.json"
            alloc_json = tmp_dir / "solved.json"
            alloc_json.write_text(json.dumps(solved), encoding="utf-8")

            build_py = tmp_dir / "make_clip_blends.py"
            build_py.write_text(
                """
import bpy, json, sys
from pathlib import Path

args = sys.argv[sys.argv.index("--") + 1:]
out_dir = Path(args[0])
solved = json.loads(Path(args[1]).read_text(encoding="utf-8"))

def make_scene(out_path: Path, bad_clip: bool):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.fps = 24
    sc.frame_start = 1
    sc.frame_end = 15

    bpy.ops.mesh.primitive_cube_add(size=2.0, location=(0.0, 0.0, 0.0))
    craft = bpy.context.active_object
    craft.name = "Eagle_1"
    craft["throttle"] = 0.50

    thruster_names = list(solved["frames"][0]["thruster_u"].keys())
    for tn in thruster_names:
        craft[f"u_{tn}"] = 0.0

    for idx, fr in enumerate(solved["frames"]):
        f = fr["frame"]
        craft.location = tuple(fr["pos"])
        craft.keyframe_insert(data_path="location", frame=f)
        for tn, val in fr["thruster_u"].items():
            craft[f"u_{tn}"] = float(val)
            craft.keyframe_insert(data_path=f'["u_{tn}"]', frame=f)

    # Tracer streak mesh: good sits at y >= +8.0 in craft local space; bad pierces back to y = -2.0
    bpy.ops.mesh.primitive_cube_add(size=2.0, location=(0.0, 0.0, 0.0))
    tracer = bpy.context.active_object
    tracer.name = "Autocannon_Tracer"
    tracer.parent = craft
    if bad_clip:
        tracer.location = (0.0, -1.0, 0.0)  # min_local_y = -2.0 < 7.5
    else:
        tracer.location = (0.0, 9.0, 0.0)   # min_local_y = 8.0 >= 7.5

    bpy.ops.wm.save_as_mainfile(filepath=str(out_path))

make_scene(out_dir / "clip_good.blend", bad_clip=False)
make_scene(out_dir / "clip_bad.blend", bad_clip=True)
""",
                encoding="utf-8",
            )
            mk = subprocess.run(
                [
                    str(anp.DEFAULT_BLENDER_EXE),
                    "--background", "--factory-startup", "--disable-autoexec", "--python-exit-code", "1",
                    "--python", str(build_py), "--", str(tmp_dir), str(alloc_json),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(mk.returncode, 0, msg=mk.stdout + mk.stderr)

            u_props = {sp.name: f"u_{sp.name}" for sp in thrusters}
            cfg = {
                "frame_start": 1,
                "frame_end": 15,
                "crafts": [{
                    "name": "Eagle_1",
                    "class": "fighter_liquid_g",
                    "throttle_prop": "throttle",
                    "mass_kg": mass,
                    "inertia_kgm2": inertia,
                    "thrusters": [sp.to_dict() for sp in thrusters],
                    "thruster_props": u_props,
                }],
                "muzzle_clip_objects": [{
                    "object": "Autocannon_Tracer",
                    "craft": "Eagle_1",
                    "frame_range": [1, 15],
                    "min_safe_local_y": 7.5,
                }],
            }
            cfg_path.write_text(json.dumps(cfg), encoding="utf-8")

            pg = subprocess.run(
                [sys.executable, str(script), "--blend", str(good_blend), "--config", str(cfg_path), "--json-out", str(out_good)],
                capture_output=True,
                text=True,
            )
            self.assertEqual(pg.returncode, 0, msg=pg.stdout + pg.stderr)
            good_rep = json.loads(out_good.read_text(encoding="utf-8"))
            self.assertEqual(good_rep["status"], "PASS")
            self.assertLess(good_rep["thruster_allocation"]["max_wrench_residual_rel"], 0.02)

            pb = subprocess.run(
                [sys.executable, str(script), "--blend", str(bad_blend), "--config", str(cfg_path), "--json-out", str(out_bad)],
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(pb.returncode, 0)
            bad_rep = json.loads(out_bad.read_text(encoding="utf-8"))
            self.assertEqual(bad_rep["status"], "FAIL")
            self.assertIn("MUZZLE_BACK_PENETRATION", {v["code"] for v in bad_rep["violations"]})


class TestAdversarialFailClosedHardening(unittest.TestCase):
    def test_fail_closed_empty_and_raw_solver_output_rejected(self):
        # 1) Empty telemetry must FAIL (never silent PASS)
        rep_empty = anp.run_audit({})
        self.assertEqual(rep_empty["status"], "FAIL")
        self.assertIn("EMPTY_AUDIT_SCOPE", {v["code"] for v in rep_empty["violations"]})
        self.assertEqual(rep_empty["coverage"]["total_checks_executed"], 0)

        # 2) Raw thruster_solver.py output piped directly into auditor must FAIL with schema error
        solved = ts.solve_trajectory_thrusters(
            [[0.0, float(i * i), 0.0] for i in range(5)],
            [[1.0, 0.0, 0.0, 0.0] for _ in range(5)],
            1.0,
            [1.0, 1.0, 1.0],
            [ts.ThrusterSpec("prop", (0.0, 0.0, 0.0), (0.0, 1.0, 0.0), 1.0, kind="main")],
            fps=1.0,
        )
        self.assertGreater(solved["summary"]["max_wrench_residual_rel"], 0.4)
        rep_raw = anp.run_audit(solved)
        self.assertEqual(rep_raw["status"], "FAIL")
        self.assertIn("UNSUPPORTED_INPUT_SCHEMA", {v["code"] for v in rep_raw["violations"]})

    def test_slowmo_time_s_kinematics_jerk_and_nan_telemetry(self):
        # Constant 120 m/s^2 (~12.24 G) over non-uniform slow-motion time_s while fps=24
        times = [0.0, 0.01, 0.021, 0.031, 0.042]
        positions = [[0.0, 0.5 * 120.0 * t * t, 0.0] for t in times]
        quats = [[1.0, 0.0, 0.0, 0.0] for _ in times]
        thrusters = [ts.ThrusterSpec("prop", (0.0, 0.0, 0.0), (0.0, 1.0, 0.0), 200.0, kind="main")]
        solved = ts.solve_trajectory_thrusters(positions, quats, 1.0, [1.0, 1.0, 1.0], thrusters, times_s=times, fps=24.0)
        data = {
            "meta": {"fps": 24.0},
            "crafts": [{
                "name": "SlowMoFighter",
                "class": "fighter",
                "mass_kg": 1.0,
                "inertia_kgm2": [1.0, 1.0, 1.0],
                "thrusters": solved["thrusters"],
                "frames": solved["frames"],
            }],
        }
        rep = anp.run_audit(data)
        self.assertEqual(rep["status"], "FAIL")
        self.assertAlmostEqual(rep["crafts"]["SlowMoFighter"]["max_g"], 120.0 / anp.G_STD, places=2)
        self.assertIn("MAX_G_EXCEEDED", {v["code"] for v in rep["violations"]})

        # Non-finite coordinates ("NaN") must FAIL instead of silently yielding 0 G PASS
        nan_data = {
            "crafts": [{
                "name": "NaNCraft",
                "frames": [{"frame": i, "pos": [0.0, 0.0, "NaN"]} for i in range(5)],
            }],
        }
        rep_nan = anp.run_audit(nan_data)
        self.assertEqual(rep_nan["status"], "FAIL")
        self.assertIn("NON_FINITE_TELEMETRY", {v["code"] for v in rep_nan["violations"]})

    def test_thruster_oob_empty_u_and_duplicate_names_rejected(self):
        # 1) Duplicate thruster names rejected in solver & auditor
        dup_specs = [
            {"name": "prop", "pos_m": [0, 0, 0], "thrust_dir": [0, 1, 0], "max_force_n": 0.5, "kind": "main"},
            {"name": "prop", "pos_m": [0, 0, 0], "thrust_dir": [0, 1, 0], "max_force_n": 1.0, "kind": "main"},
        ]
        with self.assertRaises(ValueError):
            ts.parse_thrusters(dup_specs)

        # 2) Out-of-bounds u=2.0 (200% thrust) rejected even when A*u == F_req
        times = [0.0, 1.0, 2.0, 3.0, 4.0]
        frames_oob = [
            {
                "frame": i + 1,
                "time_s": t,
                "pos": [0.0, t * t, 0.0],
                "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
                "thruster_u": {"prop": 2.0},
            }
            for i, t in enumerate(times)
        ]
        rep_oob = anp.run_audit({
            "meta": {"fps": 1.0},
            "crafts": [{
                "name": "OOBCraft",
                "mass_kg": 1.0,
                "inertia_kgm2": [1.0, 1.0, 1.0],
                "thrusters": [dup_specs[1]],
                "frames": frames_oob,
            }],
        })
        self.assertEqual(rep_oob["status"], "FAIL")
        self.assertIn("THRUSTER_COMMAND_OUT_OF_BOUNDS", {v["code"] for v in rep_oob["violations"]})

        # 3) Empty thruster_u {} must FAIL (no silent residual=0 fallback)
        frames_empty_u = [dict(fr, thruster_u={}) for fr in frames_oob]
        rep_empty_u = anp.run_audit({
            "meta": {"fps": 1.0},
            "crafts": [{
                "name": "EmptyUCraft",
                "mass_kg": 1.0,
                "inertia_kgm2": [1.0, 1.0, 1.0],
                "thrusters": [dup_specs[1]],
                "frames": frames_empty_u,
            }],
        })
        self.assertEqual(rep_empty_u["status"], "FAIL")
        codes = {v["code"] for v in rep_empty_u["violations"]}
        self.assertIn("MISSING_THRUSTER_COMMANDS", codes)
        self.assertIn("THRUSTER_RESIDUAL_EXCEEDED", codes)

    def test_fx_timing_conflicts_and_linked_impact_override_blocked(self):
        # 1) Linked event trying to undercut projectile impact_frame=30 with impact_frame=10
        rep_evt = anp.run_audit({
            "ordnance": [{"id": "A", "impact_frame": 30, "explosion_triggered": True}],
            "impact_events": [{"name": "fx", "projectile_id": "A", "frame": 10, "impact_frame": 10}],
        })
        self.assertEqual(rep_evt["status"], "FAIL")
        codes_evt = {v["code"] for v in rep_evt["violations"]}
        self.assertIn("IMPACT_FRAME_CONFLICT", codes_evt)
        self.assertIn("PREMATURE_DETONATION", codes_evt)

        # 2) fx_first_frame=30 hiding earlier frame 2 in fx_frames=[2, 30]
        rep_fx = anp.run_audit({
            "ordnance": [{
                "id": "A",
                "impact_frame": 30,
                "explosion_triggered": True,
                "fx_first_frame": 30,
                "fx_frames": [2, 30],
            }],
        })
        self.assertEqual(rep_fx["status"], "FAIL")
        codes_fx = {v["code"] for v in rep_fx["violations"]}
        self.assertIn("FX_TIMING_CONFLICT", codes_fx)
        self.assertIn("PREMATURE_DETONATION", codes_fx)

    def test_blender_exact_clearance_containment_thresholds_symmetry_fluid_and_missing_props(self):
        if not anp.DEFAULT_BLENDER_EXE.exists():
            self.skipTest("Blender executable not present on host")
        script = SCRIPT_DIR / "audit_newton_physics.py"
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            blend_path = tmp_dir / "geom_adversarial.blend"
            build_py = tmp_dir / "make_geom.py"
            build_py.write_text(
                """
import bpy, bmesh, sys
from pathlib import Path

out_path = Path(sys.argv[sys.argv.index("--") + 1])
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.render.fps = 24
sc.frame_start = 1
sc.frame_end = 5

# 1) Orthogonal skew bars: 10m long, 0.2m thick, centers 0.3m apart -> exact edge-to-edge clearance = 0.1m
bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, 0.0, 0.0))
bx = bpy.context.active_object
bx.name = "BarX"
bx.scale = (10.0, 0.2, 0.2)
bpy.ops.object.transform_apply(scale=True)

bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, 0.0, 0.3))
by = bpy.context.active_object
by.name = "BarY"
by.scale = (0.2, 10.0, 0.2)
bpy.ops.object.transform_apply(scale=True)

# 2) Full containment: Small (1m cube) completely inside Large (6m cube) centered at (20, 0, 0)
bpy.ops.mesh.primitive_cube_add(size=6.0, location=(20.0, 0.0, 0.0))
large = bpy.context.active_object
large.name = "Large"

bpy.ops.mesh.primitive_cube_add(size=1.0, location=(20.0, 0.0, 0.0))
small = bpy.context.active_object
small.name = "Small"

# 3) One-sided half mesh (+X only) for symmetry failure test
me = bpy.data.meshes.new("HalfMesh")
bm = bmesh.new()
bmesh.ops.create_cube(bm, size=1.0)
for v in bm.verts:
    v.co.x += 2.0
bm.to_mesh(me)
bm.free()
half_obj = bpy.data.objects.new("Half", me)
sc.collection.objects.link(half_obj)

# 4) Animated craft missing configured thruster custom property
bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0.0, 0.0, 0.0))
mv = bpy.context.active_object
mv.name = "Move"
for f in range(1, 6):
    mv.location = (0.0, float((f - 1) ** 2), 0.0)
    mv.keyframe_insert(data_path="location", frame=f)

bpy.ops.wm.save_as_mainfile(filepath=str(out_path))
""",
                encoding="utf-8",
            )
            mk = subprocess.run(
                [
                    str(anp.DEFAULT_BLENDER_EXE),
                    "--background", "--factory-startup", "--disable-autoexec", "--python-exit-code", "1",
                    "--python", str(build_py), "--", str(blend_path),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(mk.returncode, 0, msg=mk.stdout + mk.stderr)

            def run_cfg(name: str, cfg_obj):
                out_p = tmp_dir / f"{name}.report.json"
                cmd = [sys.executable, str(script), "--blend", str(blend_path), "--json-out", str(out_p)]
                if cfg_obj is not None:
                    cp = tmp_dir / f"{name}.cfg.json"
                    cp.write_text(json.dumps(cfg_obj), encoding="utf-8")
                    cmd += ["--config", str(cp)]
                proc = subprocess.run(cmd, capture_output=True, text=True)
                rep = json.loads(out_p.read_text(encoding="utf-8"))
                return proc.returncode, rep

            # A) No config -> FAIL EMPTY_AUDIT_SCOPE
            rc, rep = run_cfg("noconfig", None)
            self.assertNotEqual(rc, 0)
            self.assertIn("EMPTY_AUDIT_SCOPE", {v["code"] for v in rep["violations"]})

            # B) Orthogonal skew bars -> exact 0.1m clearance < 0.5m -> FAIL
            rc, rep = run_cfg("crossbar", {"clearance_pairs": [{"a": "BarX", "b": "BarY", "required_m": 0.5}]})
            self.assertNotEqual(rc, 0)
            self.assertAlmostEqual(rep["environment"]["min_clearance_seen_m"], 0.1, places=3)
            self.assertIn("CLEARANCE_PENETRATION", {v["code"] for v in rep["violations"]})

            # C) Complete containment -> FAIL with contained=True
            rc, rep = run_cfg("contain", {"clearance_pairs": [{"a": "Small", "b": "Large", "required_m": 0.5}]})
            self.assertNotEqual(rc, 0)
            self.assertEqual(rep["environment"]["min_clearance_seen_m"], 0.0)
            self.assertIn("CLEARANCE_PENETRATION", {v["code"] for v in rep["violations"]})

            # D) Global thresholds.min_clearance_m=15 applies to 14.5m pair when pair omits required_m
            rc, rep = run_cfg("global_thr", {"thresholds": {"min_clearance_m": 15.0}, "clearance_pairs": [{"a": "BarX", "b": "Small"}]})
            self.assertNotEqual(rc, 0)
            self.assertAlmostEqual(rep["environment"]["min_clearance_seen_m"], 14.5, places=3)
            self.assertIn("CLEARANCE_PENETRATION", {v["code"] for v in rep["violations"]})

            # E) One-sided mesh symmetry + non-domain fluid object -> both FAIL
            rc, rep = run_cfg("sym_fluid", {"symmetry_objects": [{"name": "Half", "tolerance_m": 0.1}], "fluid_domains": ["BarY"]})
            self.assertNotEqual(rc, 0)
            codes_sf = {v["code"] for v in rep["violations"]}
            self.assertIn("ASYMMETRIC_HULL_GAP", codes_sf)
            self.assertIn("MISSING_FLUID_DOMAIN_MODIFIER", codes_sf)

            # F) Missing Blender custom thruster property -> FAIL
            rc, rep = run_cfg("missing_prop", {
                "crafts": [{
                    "name": "Move",
                    "mass_kg": 1.0,
                    "inertia_kgm2": [1.0, 1.0, 1.0],
                    "thrusters": [{"name": "prop", "pos_m": [0, 0, 0], "thrust_dir": [0, 1, 0], "max_force_n": 100.0, "kind": "main"}],
                    "thruster_props": {"prop": "MissingChannel"},
                }]
            })
            self.assertNotEqual(rc, 0)
            self.assertIn("MISSING_THRUSTER_CHANNELS", {v["code"] for v in rep["violations"]})

    def test_fake_coverage_empty_records_ghost_refs_and_required_domains(self):
        # 1) Ghost craft reference in evasion_checks -> FAIL with 0 executed, 1 skipped
        rep_ghost = anp.run_audit({"evasion_checks": [{"craft": "no-such-craft"}]})
        self.assertEqual(rep_ghost["status"], "FAIL")
        self.assertEqual(rep_ghost["coverage"]["total_checks_executed"], 0)
        self.assertEqual(rep_ghost["coverage"]["total_checks_skipped"], 1)
        self.assertIn("UNRESOLVED_CRAFT_REFERENCE", {v["code"] for v in rep_ghost["violations"]})

        # 2) Blank ordnance / incomplete zerog / fake7 cannot forge partial_audit=False or PASS
        rep_fake7 = anp.run_audit({
            "evasion_checks": [{"craft": "no-such-craft"}],
            "ordnance": [{}],
            "zerog_vfx": [{}],
            "muzzle_clips": [{}],
            "opening_state": {"active_projectiles": 7, "preexisting_impacts": 1},
            "clearances": [{"min_distance_m": 2.0}],
            "symmetry_checks": [{"max_gap_m": 0.0}],
        })
        self.assertEqual(rep_fake7["status"], "FAIL")
        self.assertTrue(rep_fake7["coverage"]["partial_audit"])
        self.assertEqual(rep_fake7["coverage"]["total_checks_executed"], 3)
        self.assertEqual(rep_fake7["coverage"]["total_checks_skipped"], 4)
        codes = {v["code"] for v in rep_fake7["violations"]}
        self.assertIn("EMPTY_ORDNANCE_RECORD", codes)
        self.assertIn("INCOMPLETE_ZEROG_RECORD", codes)
        self.assertIn("INCOMPLETE_MUZZLE_CLIP", codes)
        self.assertIn("UNRESOLVED_CRAFT_REFERENCE", codes)

        # 3) Explicit required_domains blocks PASS when any declared domain is missing
        rep_req = anp.run_audit({
            "required_domains": ["crafts", "thruster_allocation"],
            "clearances": [{"pair": ["A", "B"], "min_distance_m": 5.0}],
        })
        self.assertEqual(rep_req["status"], "FAIL")
        self.assertIn("MISSING_REQUIRED_AUDIT_DOMAIN", {v["code"] for v in rep_req["violations"]})

    def test_partial_time_s_rejected_in_solver_cli_and_auditor(self):
        solver_script = SCRIPT_DIR / "thruster_solver.py"
        times = [0.0, 0.01, 0.021, 0.031, 0.042]
        frames_complete = [
            {
                "frame": i + 1,
                "time_s": t,
                "pos": [0.0, 0.5 * 120.0 * t * t, 0.0],
                "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
            }
            for i, t in enumerate(times)
        ]
        frames_partial = [dict(fr) for fr in frames_complete]
        del frames_partial[2]["time_s"]
        base_payload = {
            "mass_kg": 1.0,
            "inertia_kgm2": [1.0, 1.0, 1.0],
            "fps": 24.0,
            "thrusters": [{"name": "prop", "pos_m": [0, 0, 0], "thrust_dir": [0, 1, 0], "max_force_n": 200.0, "kind": "main"}],
        }
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            p_partial = tmp_dir / "partial.json"
            p_complete = tmp_dir / "complete.json"
            p_partial.write_text(json.dumps({**base_payload, "frames": frames_partial}), encoding="utf-8")
            p_complete.write_text(json.dumps({**base_payload, "frames": frames_complete}), encoding="utf-8")

            r_bad = subprocess.run([sys.executable, str(solver_script), "--input", str(p_partial)], capture_output=True, text=True)
            self.assertNotEqual(r_bad.returncode, 0)
            self.assertIn("Partial time_s", r_bad.stderr)

            r_ok = subprocess.run([sys.executable, str(solver_script), "--input", str(p_complete)], capture_output=True, text=True)
            self.assertEqual(r_ok.returncode, 0, msg=r_ok.stderr)

    def test_contradictory_external_acc_override_rejected_and_measured_opt_in(self):
        times = [0.0, 0.01, 0.021, 0.031, 0.042]
        frames_bad = [
            {
                "frame": i + 1,
                "time_s": t,
                "pos": [0.0, 0.5 * 120.0 * t * t, 0.0],
                "quat_wxyz": [1.0, 0.0, 0.0, 0.0],
                "acc": [0.0, 0.0, 0.0],  # contradicts 120 m/s^2 displacement trajectory
            }
            for i, t in enumerate(times)
        ]
        rep_bad = anp.run_audit({"meta": {"fps": 24.0}, "crafts": [{"name": "FakeZeroAcc", "frames": frames_bad}]})
        self.assertEqual(rep_bad["status"], "FAIL")
        codes = {v["code"] for v in rep_bad["violations"]}
        self.assertIn("KINEMATICS_CONSISTENCY_VIOLATION", codes)
        self.assertIn("MAX_G_EXCEEDED", codes)
        self.assertAlmostEqual(rep_bad["crafts"]["FakeZeroAcc"]["max_g"], 120.0 / anp.G_STD, places=2)

        # Explicit measured-sensor mode trusts provided acc when explicitly opted in
        rep_meas = anp.run_audit({
            "meta": {"fps": 24.0},
            "crafts": [{"name": "SensorIMU", "kinematics_source": "measured", "frames": frames_bad}],
        })
        self.assertEqual(rep_meas["status"], "PASS", msg=json.dumps(rep_meas, indent=2))
        self.assertEqual(rep_meas["crafts"]["SensorIMU"]["max_g"], 0.0)

    def test_blender_multipart_containment_explicit_frames_and_hidden_vfx(self):
        if not anp.DEFAULT_BLENDER_EXE.exists():
            self.skipTest("Blender executable not present on host")
        script = SCRIPT_DIR / "audit_newton_physics.py"
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            blend_path = tmp_dir / "round2_demo.blend"
            build_py = tmp_dir / "make_round2.py"
            build_py.write_text(
                """
import bpy, bmesh, sys
from pathlib import Path
from mathutils import Matrix

out_path = Path(sys.argv[sys.argv.index("--") + 1])
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
sc.render.fps = 24
sc.frame_start = 1
sc.frame_end = 5

# Outer closed 6m cube at origin
bpy.ops.mesh.primitive_cube_add(size=6.0, location=(0.0, 0.0, 0.0))
outer = bpy.context.active_object
outer.name = "outer"

def make_multi(name, centers):
    me = bpy.data.meshes.new(name + "_me")
    bm = bmesh.new()
    for c in centers:
        bmesh.ops.create_cube(bm, size=1.0, matrix=Matrix.Translation(c))
    bm.to_mesh(me)
    bm.free()
    obj = bpy.data.objects.new(name, me)
    sc.collection.objects.link(obj)
    return obj

# Disconnected 2-island meshes differing ONLY in vertex order (outside first vs inside first)
make_multi("outside_first", [(9.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
make_multi("inside_first", [(0.0, 0.0, 0.0), (9.0, 0.0, 0.0)])
make_multi("only_outside", [(9.0, 0.0, 0.0)])

# Bound VFX objects: permanently hidden, always visible, and properly timed (visible F3..F5)
bpy.ops.mesh.primitive_cube_add(size=0.5, location=(0.0, 0.0, 0.0))
v_hidden = bpy.context.active_object
v_hidden.name = "vfx_hidden"
v_hidden.hide_render = True

bpy.ops.mesh.primitive_cube_add(size=0.5, location=(0.0, 0.0, 0.0))
v_ok = bpy.context.active_object
v_ok.name = "vfx_timed_ok"
for f in range(1, 6):
    v_ok.hide_render = (f < 3)
    v_ok.keyframe_insert(data_path="hide_render", frame=f)

bpy.ops.wm.save_as_mainfile(filepath=str(out_path))
""",
                encoding="utf-8",
            )
            mk = subprocess.run(
                [
                    str(anp.DEFAULT_BLENDER_EXE),
                    "--background", "--factory-startup", "--disable-autoexec", "--python-exit-code", "1",
                    "--python", str(build_py), "--", str(blend_path),
                ],
                capture_output=True,
                text=True,
            )
            self.assertEqual(mk.returncode, 0, msg=mk.stdout + mk.stderr)

            def run_cfg(name: str, cfg_obj):
                out_p = tmp_dir / f"{name}.report.json"
                cp = tmp_dir / f"{name}.cfg.json"
                cp.write_text(json.dumps(cfg_obj), encoding="utf-8")
                proc = subprocess.run(
                    [sys.executable, str(script), "--blend", str(blend_path), "--config", str(cp), "--json-out", str(out_p)],
                    capture_output=True,
                    text=True,
                )
                return proc.returncode, json.loads(out_p.read_text(encoding="utf-8"))

            # 1) Multi-component containment must FAIL regardless of vertex/island order, while only_outside PASSES
            rc_out, rep_out = run_cfg("outside_first", {"clearance_pairs": [{"a": "outside_first", "b": "outer", "required_m": 0.5}]})
            self.assertNotEqual(rc_out, 0)
            self.assertEqual(rep_out["environment"]["min_clearance_seen_m"], 0.0)

            rc_in, rep_in = run_cfg("inside_first", {"clearance_pairs": [{"a": "inside_first", "b": "outer", "required_m": 0.5}]})
            self.assertNotEqual(rc_in, 0)
            self.assertEqual(rep_in["environment"]["min_clearance_seen_m"], 0.0)

            rc_ok, rep_ok = run_cfg("only_outside", {"clearance_pairs": [{"a": "only_outside", "b": "outer", "required_m": 0.5}]})
            self.assertEqual(rc_ok, 0, msg=json.dumps(rep_ok, indent=2))
            self.assertGreater(rep_ok["environment"]["min_clearance_seen_m"], 5.0)

            # 2) Explicit frames=[2] MUST NOT be skipped when step=2
            rc_s2, rep_s2 = run_cfg("skip2", {
                "step": 2,
                "clearance_pairs": [{"a": "outer", "b": "inside_first", "frames": [2]}],
                "symmetry_objects": [{"name": "outer"}],
            })
            self.assertNotEqual(rc_s2, 0)
            self.assertIn("CLEARANCE_PENETRATION", {v["code"] for v in rep_s2["violations"]})

            # 3) Bound VFX permanently hidden -> FAIL; properly timed F3..F5 -> PASS
            rc_hid, rep_hid = run_cfg("vfx_hidden", {
                "impact_events": [{"name": "Flash", "object": "vfx_hidden", "impact_frame": 3, "fx_first_frame": 3}],
            })
            self.assertNotEqual(rc_hid, 0)
            self.assertIn("BOUND_VFX_NEVER_VISIBLE", {v["code"] for v in rep_hid["violations"]})

            rc_vok, rep_vok = run_cfg("vfx_ok", {
                "impact_events": [{"name": "Flash", "object": "vfx_timed_ok", "impact_frame": 3, "fx_first_frame": 3}],
            })
            self.assertEqual(rc_vok, 0, msg=json.dumps(rep_vok, indent=2))


if __name__ == "__main__":
    unittest.main(verbosity=2)
