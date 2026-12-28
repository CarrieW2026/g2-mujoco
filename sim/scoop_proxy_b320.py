"""Collision proxy for the Rev B.2 broccoli scoop, bowl B320, from drawings BS-B320-01..04 (2026-12-03).

There is no CAD model of this scoop on this machine, only the drawing PDF, so the shape is rebuilt here
from the drawing's dimensions as convex pieces and written where g2_model.py looks for a scoop:

    G2/cad/broccoli_scoop/revb2/out/s320/collision_proxy.json   ->   G2_TOOL=revb2_s320

Rev B.2 does not bolt to the flange: a saddle slides onto the OmniPicker housing and the fingers sit
between the roof and floor arm plates. The scoop model is built on the arm without a gripper, so the
OmniPicker's own collision hulls (fingers closed) and mass are part of this tool.

Frame (arm_r_end_link, metres): z along the gripper axis toward the fingertips, x the direction the
fingers open in. As in the mounting video and the front view of BS-B320-01, the two fingers open toward
the roof and floor arm plates, so the bowl floor normal runs along x and the bowl width along y (the
wrist camera, on the gripper's +y side, looks out past a side wall). The bowl opens toward +x; which
finger is on the roof side is not on the drawing (ROLL_DEG=90 is the other way round). The left arm is
the mirror image in y (as the official gripper is).

Dimensions are the drawing's where it gives them (inner W 320, L 260, H 150, mouth side wall 45, floor
10 deg up from the gripper axis, lip bead d8 on the gripper axis, 433 mm from the gripper rear face to
the lip, 139 mm to the back wall top, wall 3 mm, tool 0.836 kg) and scaled off the 1:2.5 views
otherwise (arm plate and saddle envelopes). Change the numbers in B320 to try another bowl.

    .venv/Scripts/python scoop_proxy_b320.py        (or .venv/bin/python on macOS / Linux)
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
# ROLL_DEG turns the scoop (not the gripper) about the gripper axis from a bowl that opens toward +y.
# 270 (default, the mounting in the video): opens toward +x, fingers spread toward the arm plates -> tag s320
# (G2_TOOL=revb2_s320). 90: opens toward -x (the other finger on the roof side) -> tag s3201.
ROLL_DEG = int(os.environ.get("ROLL_DEG", "270"))
if ROLL_DEG not in (90, 270):
    raise SystemExit("ROLL_DEG must be 270 (default) or 90: the fingers must spread toward the arm plates")
TAG = "s320" if ROLL_DEG == 270 else "s3201"
OUT = ROOT.parent / "G2" / "cad" / "broccoli_scoop" / "revb2" / "out" / TAG / "collision_proxy.json"

MM = 1e-3
B320 = dict(
    rear_face_z=5.1,          # gripper rear face in arm_r_end_link (official gripper_r_base_link offset)
    lip_from_rear=433.0,      # rear face to the lip bead's outer edge (BS-B320-01)
    bead_d=8.0,
    inner_w=320.0, inner_l=260.0, back_h=150.0, mouth_h=45.0,
    floor_tilt_deg=10.0,      # floor up from the gripper axis toward the lip
    back_lean_mm=32.0,        # back wall top this far behind its foot (scaled off the front view)
    rake_deg=35.0,            # front rake of the side walls' front edge
    wall=3.0, rim=6.0,        # wall thickness, side-wall top flange
    plate_y=50.0, plate_t=3.0, plate_z0=92.0, plate_neck_z=125.0, plate_w=80.0,   # roof / floor arm plates
    saddle_z=(21.6, 64.4), saddle_half_x=60.0, saddle_half_y=65.0,              # saddle and gate envelope
    mass_bowl=0.649, mass_saddle=0.187,                                         # BS-B320-02 mass summary
    # flat floor pitch for carrying, lip up (ASSUMED: product rests on the back wall); CARRY_PITCH_DEG overrides
    carry_pitch_deg=float(os.environ.get("CARRY_PITCH_DEG", "10")),
    volume_L=7.4,
)


def _gripper_hulls() -> tuple[list[tuple[str, np.ndarray]], float, np.ndarray]:
    """OmniPicker collision hulls (fingers closed), its mass and centre of mass, in arm_r_end_link.
    Read from the official model in a child process (g2_model reads G2_TOOL at import)."""
    code = r"""
import json, sys, numpy as np, mujoco
sys.path.insert(0, %r)
import g2_model
m = g2_model.build_model(); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
e = m.body("arm_r_end_link").id; pe, Re = d.xpos[e], d.xmat[e].reshape(3, 3)
out, mass, mom = [], 0.0, np.zeros(3)
for b in range(m.nbody):
    if m.body(b).name.startswith("gripper_r"):
        mass += m.body_mass[b]; mom += m.body_mass[b] * (Re.T @ (d.xipos[b] - pe))
for g in range(m.ngeom):
    name = m.body(m.geom_bodyid[g]).name
    if name.startswith("gripper_r") and m.geom_contype[g] and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH:
        k = m.geom_dataid[g]; v = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
        w = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        out.append([name.replace("gripper_r_", "grip_"), ((w - pe) @ Re).tolist()])
print(json.dumps(dict(hulls=out, mass=mass, com=(mom / mass).tolist())))
""" % str(ROOT)
    env = {**os.environ, "G2_TOOL": "omnipicker"}
    env.pop("G2_CAMERA", None)
    res = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True, check=True, cwd=ROOT)
    doc = json.loads(res.stdout.strip().splitlines()[-1])
    return [(n, np.array(v)) for n, v in doc["hulls"]], doc["mass"], np.array(doc["com"])


def _prism(profile_zy: list[tuple[float, float]], x0: float, x1: float) -> np.ndarray:
    """A convex profile in the (z, y) plane, extruded along x from x0 to x1 (all mm) -> vertices (m)."""
    return np.array([(x, y, z) for z, y in profile_zy for x in (x0, x1)]) * MM


def build(p: dict = B320) -> dict:
    t = np.radians(p["floor_tilt_deg"])
    fwd = np.array([np.sin(t), np.cos(t)])                    # (y, z) along the floor toward the lip
    nrm = np.array([np.cos(t), -np.sin(t)])                   # (y, z) floor normal, opening side
    lip_z = p["rear_face_z"] + p["lip_from_rear"] - p["bead_d"] / 2
    lip = np.array([0.0, lip_z])                              # (y, z) bead centre, on the gripper axis
    front = lip - fwd * p["bead_d"] / 2                       # inner floor meets the bead
    rear = front - fwd * p["inner_l"]                         # inner floor meets the back wall
    up = np.array([1.0, 0.0])                                 # +y
    back_top = rear + np.array([np.sqrt(p["back_h"] ** 2 - p["back_lean_mm"] ** 2), -p["back_lean_mm"]])
    r = np.radians(p["rake_deg"])
    mouth_top = front + p["mouth_h"] * (np.cos(r) * nrm - np.sin(r) * fwd)   # rake leans back from the lip
    hw, w = p["inner_w"] / 2, p["wall"]
    zy = lambda v: (float(v[1]), float(v[0]))                 # noqa: E731  (y, z) -> (z, y) profile point
    pieces = []
    # floor plate, under the inner floor surface
    floor = [rear, front, front - nrm * w, rear - nrm * w - fwd * w]
    pieces.append(("floor_flat", _prism([zy(v) for v in floor], -hw - w, hw + w)))
    # back wall, behind its inner face
    bdir = (back_top - rear) / np.linalg.norm(back_top - rear)
    bn = np.array([-bdir[1], bdir[0]]) * -1                   # pointing back (toward the gripper)
    if bn[1] > 0:
        bn = -bn
    back = [rear - nrm * w, back_top, back_top + bn * w, rear - nrm * w + bn * w]
    pieces.append(("bowl_back", _prism([zy(v) for v in back], -hw - w, hw + w)))
    # side walls (profile floor rear, back top, mouth top, lip) with the top flange outboard
    side = [rear - nrm * w, back_top, mouth_top, front - nrm * w]
    for s, (a, b) in (("r", (hw, hw + w + p["rim"])), ("l", (-hw - w - p["rim"], -hw))):
        pieces.append((f"bowl_side_{s}", _prism([zy(v) for v in side], a, b)))
    # lip bead
    c, rb = lip, p["bead_d"] / 2
    bead = [c + rb * np.array([np.cos(a), np.sin(a)]) for a in np.linspace(0, 2 * np.pi, 12, endpoint=False)]
    pieces.append(("bowl_lip", _prism([zy(v) for v in bead], -hw - w, hw + w)))
    # roof and floor arm plates: an 80 mm neck from the saddle, flaring to the back wall
    for name, y in (("plate_roof", p["plate_y"]), ("plate_floor", -p["plate_y"])):
        sgn = 1 if y > 0 else -1
        # where the back wall's outer face reaches this height
        k = (y - rear[0]) / (back_top[0] - rear[0])
        z_back = float(rear[1] + k * (back_top[1] - rear[1])) - w
        y0, y1 = sorted((y, y + sgn * p["plate_t"]))
        V = []
        for z, half in ((p["plate_z0"], p["plate_w"] / 2), (p["plate_neck_z"], p["plate_w"] / 2), (z_back, hw)):
            V += [(x, yy, z) for x in (-half, half) for yy in (y0, y1)]
        pieces.append((name, np.array(V) * MM))
    # saddle, gate and index plunger envelope round the gripper housing
    z0, z1 = p["saddle_z"]
    hx, hy = p["saddle_half_x"], p["saddle_half_y"]
    zr = p["rear_face_z"]
    pieces.append(("saddle", np.array([(x, y, z) for x in (-hx, hx) for y in (-hy, hy)
                                       for z in (zr + z0, zr + z1)]) * MM))
    a = np.radians(ROLL_DEG)
    Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    pieces = [(n, V @ Rz.T) for n, V in pieces]
    grip, grip_mass, grip_com = _gripper_hulls()
    pieces += grip

    # mass: bowl assembly at the bowl's centroid, saddle group at the saddle, gripper at its own centre
    bowl_V = np.vstack([V for n, V in pieces if n.startswith(("bowl_", "plate_", "floor_"))])
    bowl_c = bowl_V.mean(0)  # already turned by ROLL_DEG
    saddle_c = np.array([0, 0, (zr + (z0 + z1) / 2) * MM])
    masses = [(p["mass_bowl"], bowl_c), (p["mass_saddle"], saddle_c), (grip_mass, grip_com)]
    mass = sum(m for m, _ in masses)
    com = sum(m * c for m, c in masses) / mass

    # struck load: the side-wall outline (floor rear, back top, mouth top, lip) times the inner width
    poly = np.array([rear, back_top, mouth_top, front])
    yv, zv = poly[:, 0], poly[:, 1]
    cross = yv * np.roll(zv, -1) - np.roll(yv, -1) * zv
    area = 0.5 * cross.sum()
    cy = ((yv + np.roll(yv, -1)) * cross).sum() / (6 * area)
    cz = ((zv + np.roll(zv, -1)) * cross).sum() / (6 * area)
    vol_L = abs(area) * p["inner_w"] * 1e-6

    xyz = lambda v: (Rz @ [0.0, float(v[0]) * MM, float(v[1]) * MM]).tolist()  # noqa: E731
    ax = lambda v: (Rz @ [0.0, float(v[0]), float(v[1])]).tolist()  # noqa: E731
    centre = (rear + front) / 2
    return {
        "note": "Rev B.2 broccoli scoop, bowl B320, on the OmniPicker (gripper hulls included), rebuilt from "
                "drawings BS-B320-01..04 by sim/scoop_proxy_b320.py. Concept design; bowl opening side assumed.",
        "frame": "arm_r_end_link", "units": "m",
        "left_arm": "mirror: left end link coordinates are (x, -y, z)", "roll_deg": ROLL_DEG,
        "option": "B320", "m_deg": p["floor_tilt_deg"], "ramp_deg": 0.0,
        "best_carry_pitch_deg": p["carry_pitch_deg"],
        "pieces": [{"name": n, "vertices_m": np.round(V, 6).tolist()} for n, V in pieces],
        "tcp": {
            "lip_centre": {"xyz_m": xyz(lip)},
            "bowl_centre": {"xyz_m": xyz(centre)},
            "ramp_start_centre": {"xyz_m": xyz(front)},
            "axes_in_end_link": {"floor_forward_a": ax(fwd),
                                 "floor_normal_a": ax(nrm),
                                 "ramp_forward": ax(fwd)},
        },
        "payload_for_the_sim": {
            "tool_mass_kg": round(mass, 4), "tool_com_m": np.round(com, 5).tolist(),
            "struck_volume_L": round(vol_L, 2), "struck_centroid_m": (Rz @ [0.0, float(cy) * MM, float(cz) * MM]).tolist(),
            "mass_note": f"scoop {p['mass_bowl'] + p['mass_saddle']:.3f} kg (drawing estimate) + OmniPicker "
                         f"{grip_mass:.3f} kg (official model)",
        },
    }


if __name__ == "__main__":
    doc = build()
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(doc, indent=1))
    pay = doc["payload_for_the_sim"]
    print(f"{OUT}\n  {len(doc['pieces'])} pieces, mass {pay['tool_mass_kg']} kg, struck volume "
          f"{pay['struck_volume_L']} L (drawing: {B320['volume_L']} L), lip at {doc['tcp']['lip_centre']['xyz_m']}")
