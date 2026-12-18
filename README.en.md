<div align="center">

<img src="./assets/logo.svg" alt="hard-scifi-physics-vfx logo" width="148" />

# hard-scifi-physics-vfx

**Hard Sci-Fi Newtonian Spaceflight · 6-DoF Thruster Allocation Solver · Pre-Render Hard-Gate Auditor · Optional Aerospace Sanity-Check Reference**

<p>
  <a href="./README.md"><img src="https://img.shields.io/badge/%E8%AF%AD%E8%A8%80-%E7%AE%80%E4%BD%93%E4%B8%AD%E6%96%87-374151?style=for-the-badge" alt="简体中文"></a>
  <a href="./README.zh-TW.md"><img src="https://img.shields.io/badge/%E8%AA%9E%E8%A8%80-%E7%B9%81%E9%AB%94%E4%B8%AD%E6%96%87-374151?style=for-the-badge" alt="繁體中文"></a>
  <a href="./README.en.md"><img src="https://img.shields.io/badge/Language-English-2563eb?style=for-the-badge" alt="English"></a>
  <a href="./README.ja.md"><img src="https://img.shields.io/badge/%E8%A8%80%E8%AA%9E-%E6%97%A5%E6%9C%AC%E8%AA%9E-374151?style=for-the-badge" alt="日本語"></a>
</p>

<p>
  <img src="https://img.shields.io/badge/Python-3.10%2B%20Zero%20Deps-059669?style=flat-square" alt="Python Zero Dependencies">
  <img src="https://img.shields.io/badge/Blender-5.x%20Compatible-ea580c?style=flat-square" alt="Blender 5.x">
  <img src="https://img.shields.io/badge/Physics%20Gate-Hard%20Blocking-dc2626?style=flat-square" alt="Hard Blocking Gate">
  <img src="https://img.shields.io/badge/Aerospace%20Ref-Optional%20Sanity--Check-7c3aed?style=flat-square" alt="Optional Aerospace Reference">
  <img src="https://img.shields.io/badge/Unit%20Tests-27%20Passed-16a34a?style=flat-square" alt="27 Unit Tests Passed">
</p>

</div>

---

## Overview

`hard-scifi-physics-vfx` is a reusable **Agent Skill** (for Codex, Claude Code, Antigravity, Copilot CLI, etc.) and **zero-dependency Python toolchain** built for physically grounded hard sci-fi spaceflight, naval/fighter combat VFX, and Blender 5.x production pipelines.

It distills real production lessons into a **6-DoF rigid-body thruster allocation solver, technical reference manuals, a programmatic pre-render hard-gate auditor, and an optional engineering dynamics & aerospace physics sanity-check handbook**—enforcing hard Newtonian causality (eliminating high-throttle vacuum braking, hand-keyed RCS desync, dodging empty air, backward-piercing tracers, premature detonations, and terrestrial mushroom clouds in Zero-G) while catching accidental orbital, re-entry, thermal, rotating-mechanism, and atmospheric-flight absurdities without constraining creative sci-fi tech.

---

## Core Capabilities & Optional Reference

1. **6-DoF Rigid-Body Newtonian Thruster Allocation Solver ([`scripts/thruster_solver.py`](./scripts/thruster_solver.py))**
   - Zero external dependencies (Python 3 stdlib only), supporting both uniform and time-ramped slow-motion timestamps $\tau(f)$.
   - Computes exact body-frame linear acceleration $\mathbf{a}_b = \mathbf{q}^{-1}\ddot{\mathbf{p}}$, Lie-algebra angular velocity $\boldsymbol{\omega}_b$, angular acceleration $\dot{\boldsymbol{\omega}}_b$, and Euler rigid-body wrench demands $\mathbf{F}_{\text{req}}, \boldsymbol{\tau}_{\text{req}}$ from arbitrary trajectory samples $\mathbf{p}(\tau), \mathbf{q}(\tau)$, mass $m$, and inertia tensor $\mathbf{I}$.
   - Uses diagonally preconditioned adaptive-restart FISTA with exact Active-Set linear polishing to solve bounded non-negative thrust commands $u_k(\tau) \in [0, 1]$ (`< 2%` normalized wrench residual).
   - Ships with a **Fly-by-Wire Vacuum Space Fighter** preset (`Main_L/R` axial `+Y`, zero-lever-arm ventral CoM `+Z` centripetal RCS, aft pitch RCS, wingtip pure roll couples, keel yaw RCS) plus a $C^3$-continuous septic smoothstep (`c3_smoothstep`).
2. **Newtonian Spaceflight & Threat-Causal Evasion Doctrine ([`references/newtonian-spaceflight.md`](./references/newtonian-spaceflight.md))**
   - Mandates unified 6-DoF thruster allocation across all main engines and RCS ports (forbids hand-animated isolated RCS pulses).
   - Enforces $C^3$-smooth roll profiles with 100% wingtip roll-couple synchronization and full attitude-RCS shutoff during zero-angular-acceleration cruise.
   - Enforces **threat-triggered evasion**: disciplined level cruise by default, triggering asymmetric 3D evasion only when real incoming ordnance intersects the un-evaded straight-line corridor (zero "dodging empty air").
3. **Ballistics, Muzzle Dynamic Clipping & Impact Causality ([`references/ballistics-and-ordnance.md`](./references/ballistics-and-ordnance.md))**
   - Live evaluated `matrix_world` muzzle launches, parent velocity inheritance, forward firing cones, and full-frame instantaneous velocity alignment (zero crab-walking).
   - **Muzzle Dynamic Clipping**: clamps tracer streaks to $s_{\text{tail}} = \max(0, s_{\text{front}} - L_{\text{streak}})$ and checks local axial bounds so streaks and muzzle flashes never pierce backward through the fuselage or engines.
   - **Zero Premature Detonation Causality**: enforces `fx_first_frame >= impact_frame` across every fireball, flash, OpenVDB plume, and hull breach, banning early detonations and unattributed ghost sparks.
4. **Pre-Render Hard-Gate Physics Auditor ([`scripts/audit_newton_physics.py`](./scripts/audit_newton_physics.py))**
   - **Fail-Closed Blocking Gate**: exits non-zero (`1`) on any threshold violation, empty audit (`total_checks_executed == 0`), invalid schema (e.g., raw solver output), non-finite `NaN/Inf` values, missing channels, out-of-bounds thrust `u ∉ [0,1]`, or conflicting FX timestamps, and emits explicit per-domain `coverage` metrics.
   - Runs standalone on telemetry JSON or headlessly inside Blender 5.x on `.blend` scenes (exact edge-to-edge clearance, closed-solid containment detection, `BVHTree` armor impacts, bidirectional hull symmetry, and Zero-G fluid domain verification).
5. **Optional Engineering Dynamics & Aerospace Sanity-Check Reference ([`references/engineering-dynamics-and-aerospace-reference.md`](./references/engineering-dynamics-and-aerospace-reference.md))**
   - **Explicitly optional (not a hard blocking gate)** so creative sci-fi tech remains unconstrained while catching accidental physics absurdities across rigid-body inertia, rotating-frame Coriolis forces, inelastic impacts, two-plane dynamic balancing & gear trains, astrodynamics, vacuum nozzle plumes, re-entry heating, radiative thermal balance, atmospheric turns, and aeroelastic flutter.

---

## 1. Hard-Gate Thresholds Summary (Mandatory Blocking Gate)

| Check | Hard Gate (`FAIL` blocks render) |
|---|---|
| Craft G-Load & Jerk | Standard fighter `≤ 9.0 G` (liquid-G cockpit `≤ 12.5 G`), capital ship `≤ 2.0 G`, Jerk `≤ 120 G/s` |
| Throttle–Accel Causality | No sustained retrograde deceleration ($a_\parallel < -0.5\text{ m/s}^2$) while `throttle > 0.5` without retro burn |
| 6-DoF Allocation & RCS Sync | Wrench residual `< 2%`; 100% roll-accel ↔ wingtip RCS sync; ventral `rcs_trans` parasitic lever arm `≤ 0.05 m` |
| Threat-Triggered Evasion | Every evasive maneuver window must have real incoming threat(s) crossing straight-line corridor `≤ 20 m` |
| Muzzle Clipping & Ballistics | Muzzle offset `< 0.15 m`, cone `≤ 20°`, crab angle `< 1.5°`, zero backward tracer/flash penetration |
| Armor Hit & Impact Causality | `BVHTree` surface error `< 0.5 m`, front-facing normal, `fx_first_frame >= impact_frame` (0 early detonations) |
| Zero-G VFX & Geometry QA | `gravity = buoyancy_density = buoyancy_heat = 0.0`; clearance `≥ 0.5 m`; mirrored hull symmetry verified |

---

## 2. Optional Engineering Physics Sanity-Check Coverage (Non-Blocking)

> See [`references/engineering-dynamics-and-aerospace-reference.md`](./references/engineering-dynamics-and-aerospace-reference.md) (Chinese handbook with standard engineering equations). Strictly **optional**—used for quick parameter estimates and spotting accidental physics contradictions, **never a blocking render gate**.

| Domain | Core Engineering Methods & Formulas | Typical Absurdities Caught |
|---|---|---|
| **Rigid-Body Dynamics & Inertia** | $t\text{-}n$ curvature accel, rotating-frame Coriolis $2\boldsymbol{\omega}\times\mathbf{v}_{\text{rel}}$, d'Alembert apparent G-load, inelastic CoR ($e<1$) impact splitting, eccentric spin $\omega'=m_bv_bd_\perp/I$, parallel-axis theorem $I_P=\bar{I}+md^2$ | Center-of-mass hits spinning ships violently, 100% elastic armor bounce, radial drops inside spinning stations ignoring Coriolis deflection, guessed inertia tensors or double-counted kinetic energy |
| **Rotating Mechanisms & Gears** | Single-plane static balance $\sum m_i\mathbf{R}_i=0$ vs two-plane dynamic couple balance $\sum m_i\mathbf{R}_i z_i=0$, external gear ratio $\omega_2/\omega_1=-N_1/N_2$ & compound gear trains | Damaged spinning ring station rotating smoothly with zero wobble/nutation, large gears spinning faster than mating pinions or external meshing gears turning the same direction |
| **Astrodynamics, Propulsion, Re-entry & Thermal** | Vis-viva & $r=R+h$, Hohmann vs bi-elliptic threshold, plane change $\Delta V=2V_i\sin(\alpha/2)$, Tsiolkovsky rocket equation, vacuum under-expanded nozzles, ballistic peak G-load $a_{\max}=\frac{V^2\beta\sin\gamma}{2e}$ & blunt-body heat $Q\propto C_f/C_D$, Stefan–Boltzmann radiation $Q=\varepsilon\sigma A T^4$ | Atmospheric shock diamonds in vacuum plumes, "instant deep-freeze in vacuum" with no warship radiators, casual $60^\circ$ LEO plane turns, needle-sharp fighters diving straight into atmosphere at $7.7\text{ km/s}$ unscathed |
| **Atmospheric Flight & Aeroelasticity** | Induced drag & accelerated high-G stall, coordinated turn $n=1/\cos\phi$ & $R=V^2/(g\tan\phi)$, full 6-DoF Euler equations with $I_{xz}$ coupling, Short Period / Phugoid / Dutch Roll / Spiral modes, forward-sweep divergence & bending-torsion flutter | Wing-level ($\phi=0^\circ$) tight high-speed atmospheric turns, treating stall as "too slow" only, rigid up-and-down wing flapping instead of coupled bending-torsion flutter during overspeed breakup |

---

## Repository Structure

```text
hard-scifi-physics-vfx/
├── SKILL.md                                             # Agent skill entry point & 5-step hard physics gate
├── README.md / README.zh-TW.md / README.en.md / README.ja.md  # 4-language docs (ZH-CN / ZH-TW / EN / JA switcher)
├── assets/                                              # Brand emblem (logo.svg / logo.png) & GitHub social preview
├── agents/openai.yaml                                   # Cross-agent interface metadata
├── references/
│   ├── newtonian-spaceflight.md                         # 6-DoF dynamics, thruster allocation, C³ roll & causal evasion
│   ├── ballistics-and-ordnance.md                       # Launch physics, dynamic muzzle clipping & impact causality
│   ├── zerog-vfx-and-acoustics.md                       # Zero-G OpenVDB, fracture inertia, vacuum acoustics, AgX color
│   ├── blender-physics-and-rigging-qa.md                # Blender 5.x caching, symmetry sealing, BVHTree QA & pre-roll
│   └── engineering-dynamics-and-aerospace-reference.md  # Optional dynamics & aerospace sanity-check handbook
└── scripts/
    ├── thruster_solver.py                               # Zero-dependency 6-DoF Newtonian thruster allocation solver
    ├── audit_newton_physics.py                          # Standalone JSON / Blender .blend hard-gate auditor
    └── test_audit_newton_physics.py                     # 27 positive/negative unit tests (including headless Blender & adversarial regression)
```

---

## Quick Start & Agent Setup

### Using as an AI Agent Skill
Clone or symlink this repository into your agent's `skills/hard-scifi-physics-vfx/` directory (e.g., `~/.codex/skills/`, `~/.claude/skills/`, `~/.gemini/config/skills/`, or workspace `.agents/skills/`). The agent will automatically discover [`SKILL.md`](./SKILL.md), all reference manuals, and the Python scripts.

### Standalone CLI Usage

```bash
set -euo pipefail

# 1. Run all 27 unit tests (zero external dependencies; auto-runs Blender .blend & adversarial tests if Blender 5.x is installed)
python scripts/test_audit_newton_physics.py -v

# 2. Solve 6-DoF rigid-body thruster allocation commands (separate stage output)
python scripts/thruster_solver.py --input flight_pose.json --json-out 01_thruster_alloc.json

# 3. Audit standalone physics telemetry JSON (distinct report file; never overwrite prior stage)
python scripts/audit_newton_physics.py --input physics_telemetry.json --json-out 02_telemetry_audit.json

# 4. Audit a Blender .blend scene headlessly (distinct report file; pass local Blender via --blender-exe)
python scripts/audit_newton_physics.py \
  --blend shot.blend \
  --config scene_audit_config.json \
  --blender-exe "/path/to/blender" \
  --json-out 03_scene_audit.json
```
