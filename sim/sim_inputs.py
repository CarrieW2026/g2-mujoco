"""Print every input the simulation uses, read from the built model, as a Markdown data sheet to check
before planning: the robot (official model, joints, limits, masses), the end effector, the workcell
(layout, bin, cutout, destination, start pose), the planning rules and the replay speeds.

    LAYOUT=revE G2_TOOL=revb2_s320 .venv/Scripts/python sim_inputs.py > out/sim_inputs.md

The environment variables are the same as for the planners; nothing is planned or written except stdout.
"""
from __future__ import annotations

import os
import sys

import mujoco
import numpy as np

import g2_model
import ik

IN = g2_model.IN


def row(*cells) -> str:
    return "| " + " | ".join(str(c) for c in cells) + " |"


def main() -> int:
    if not g2_model.DEST_BOX["on"] and os.environ.get("HOPPER_OVERHEAD", "1") == "1":
        g2_model.BAIL["on"] = g2_model.JIB["on"] = True     # as plan_scoop.py has them; HOPPER_OVERHEAD=0 leaves them out
    m = g2_model.build_model()
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    out = []
    p = out.append

    p("# Simulation inputs\n")
    env = {k: os.environ[k] for k in sorted(os.environ) if k in (
        "LAYOUT", "G2_TOOL", "G2_ARM", "G2_CAMERA", "DEST", "BIN_HEIGHT_IN", "HOPPER_RIM_IN", "HOPPER_BAIL", "HOPPER_JIB",
        "START_POSE_IN", "CARRY_PITCH_DEG")}
    p(f"Settings: `{env or 'all defaults'}`\n")

    # ---- robot --------------------------------------------------------------------------------------------
    p("## 1. Robot (official AgiBot model)\n")
    p(row("Item", "Value", "Source"))
    p(row("---", "---", "---"))
    p(row("Model", "genie_sim_robot_model, robots/genie/g2", f"github.com/AgibotTech, commit {g2_model.OFFICIAL_COMMIT[:10]}"))
    p(row("Arm type", g2_model.ARM, "G2_ARM; must match the real robot"))
    p(row("End effector", g2_model.TOOL, "G2_TOOL"))
    robot_bodies = [b for b in range(1, m.nbody) if m.body_rootid[b] == m.body("base_link").id]
    mass = sum(m.body_mass[b] for b in robot_bodies)
    p(row("Total robot mass in the model", f"{mass:.1f} kg", "official URDF inertials (+ tool)"))
    zs = [d.geom_xpos[g][2] + m.geom_rbound[g] for g in range(m.ngeom) if m.body_rootid[m.geom_bodyid[g]] == m.body("base_link").id]
    p(row("Height at the zero pose (bounding)", f"{max(zs):.2f} m", "model"))
    p(row("Mobile base", "x / y / yaw driven as a whole (swerve chassis, no wheel dynamics)", "g2_model.build_model"))
    p("")
    p("### Joints\n")
    p(row("Group", "Joint", "Range (deg)", "Reset pose (deg)"))
    p(row("---", "---", "---", "---"))
    groups = [("torso", ik.BODY), ("head", ik.HEAD), ("right arm", ik.ARM_R), ("left arm", ik.ARM_L)]
    if g2_model.HAS_GRIPPER:
        groups.append(("grippers", [ik.GRIP_R, ik.GRIP_L]))
    for name, joints in groups:
        for j in joints:
            jid = m.joint(j).id
            lo, hi = np.degrees(m.jnt_range[jid])
            reset = ik.RESET_POSE.get(j)
            p(row(name, j, f"{lo:.1f} to {hi:.1f}", "" if reset is None else f"{np.degrees(reset):.1f}"))
    p("")
    p("Coupled torso and wrist limits: `coupled_constraints.yaml` (AgiBot), checked with a margin of "
      f"{np.degrees(ik.COUPLED_MARGIN):.1f} deg; every joint stays {np.degrees(ik.LIMIT_MARGIN):.1f} deg off its hard limit.\n")

    # ---- tool ---------------------------------------------------------------------------------------------
    p("## 2. End effector\n")
    if g2_model.HAS_GRIPPER:
        p("Two OmniPicker grippers from the official model; TCP 0.131 m past gripper_*_base_link.\n")
    else:
        doc = g2_model.load_tool_proxy("r")
        bowl = g2_model.bowl_frame("r", doc)
        pay = doc["payload_for_the_sim"]
        p(row("Item", "Value"))
        p(row("---", "---"))
        p(row("File", g2_model.tool_proxy_path("r")))
        p(row("Note", doc.get("note", "")))
        p(row("Collision pieces", f"{len(doc['pieces'])}: " + ", ".join(pc["name"] for pc in doc["pieces"])))
        p(row("Mass (on each arm)", f"{pay['tool_mass_kg']} kg  ({pay.get('mass_note', '')})"))
        p(row("Lip centre (TCP) from the flange", f"{np.linalg.norm(bowl['lip_centre']) * 1e3:.0f} mm"))
        p(row("Struck volume", f"{pay['struck_volume_L']} L"))
        p(row("Carry pitch of the floor (lip up)", f"{bowl['best_carry_pitch_deg']} deg"))
        if "roll_deg" in doc:
            p(row("Mounting roll (scoop_proxy_b320.py ROLL_DEG)", f"{doc['roll_deg']} deg"))
        V = np.vstack([np.array(pc["vertices_m"]) for pc in doc["pieces"]])
        size = (V.max(0) - V.min(0)) * 1e3
        p(row("Envelope in the end-link frame (x, y, z)", f"{size[0]:.0f} x {size[1]:.0f} x {size[2]:.0f} mm"))
        p("")

    # ---- workcell -----------------------------------------------------------------------------------------
    p("## 3. Workcell (inches, room frame: origin at the lower-left inside corner, x right, y up)\n")
    sb, cut, op = g2_model.SOURCE_BIN, g2_model.bin_cutout(), g2_model.dest_opening()
    p(row("Item", "Value"))
    p(row("---", "---"))
    p(row("Layout", f"{g2_model.LAYOUT} (drawing G1-LAY-001)"))
    p(row("Room", f"{g2_model.ROOM['w']} x {g2_model.ROOM['d']}"))
    p(row("Robot start (x, y, heading)", os.environ.get("START_POSE_IN", g2_model.START_POSE_DEFAULT)))
    p(row("Source bin lower-left (x, y)", f"({sb['x0']}, {sb['y0']})"))
    p(row("Source bin size (x by y, height)", f"{sb['w']} x {sb['d']}, H {sb['h']}, wall {sb['wall']}"))
    p(row("Bin cutout", "none" if not cut else
          f"wall {cut['side']}, {cut['w']} wide, sill {cut['sill']} above the floor, centre {cut['x']:+} from the wall middle"))
    p(row("Destination", f"{op['kind']} ({op['shape']}), centre {tuple(op['centre'])}, clear size {tuple(op['size'])}, "
          f"rim {op['rim']}, depth {op['depth']}"))
    if op["kind"] == "hopper":
        hb, hp = g2_model.HOPPER_BASE, g2_model.HOPPER
        p(row("Hopper base", f"lower-left ({hb['x0']}, {hb['y0']}), {hb['w']} x {hb['d']}, H {hb['h']}"))
        x0, y0, x1, y1 = g2_model.riser_footprint()
        p(row("Riser box under the drum", f"{x1 - x0:g} x {y1 - y0:g}, x {x0:g} to {x1:g}, y {y0:g} to {y1:g}"))
        p(row("Above the hopper", f"bail {'on' if g2_model.BAIL['on'] else 'off'}, jib {'on' if g2_model.JIB['on'] else 'off'} "
              "(sizes are estimates from the old site description)"))
        if g2_model.BAIL["on"]:
            b = g2_model.BAIL
            p(row("Bail", f"band {b['band']} x {b['thick']}, span {b['span']}, underside {b['clear']} above the rim at the "
                  f"centre and {b['end_clear']} at the ends; eye top {g2_model.bail_eye_top_in():.1f} above the floor"))
        if g2_model.JIB["on"]:
            j = g2_model.JIB
            for c in g2_model.JIB_POST_CORNERS:
                j["corner"] = c
                foot = g2_model.jib_points()["post_foot"]
                p(row(f"Jib post at {c}", f"({foot[0]:.2f}, {foot[1]:.2f}), d {j['post_dia']}, top {j['post_top']} above the rim"))
            j["corner"] = "front_right"
            p(row("Jib arm", f"{j['arm_h']} x {j['arm_w']}, {j['arm_joint']} above the rim at the post, {j['arm_tip']} over the drum"))
    p("")
    names = sorted({m.geom(g).name.rsplit("_", 1)[0] if m.geom(g).name.startswith("hopper_wall") else m.geom(g).name
                    for g in range(m.ngeom) if m.body_rootid[m.geom_bodyid[g]] == 0 and m.geom(g).name})
    p(f"Workcell geoms in the model: {', '.join(names)}\n")

    # ---- rules --------------------------------------------------------------------------------------------
    p("## 4. Planning rules (checked at every waypoint and along every move)\n")
    p(row("Rule", "Value"))
    p(row("---", "---"))
    p(row("Robot, tool to the workcell", f"{ik.ENV_CLEARANCE * 1e3:.0f} mm"))
    p(row("Robot parts to each other", f"{ik.SELF_CLEARANCE * 1e3:.0f} mm"))
    p(row("Scoop to scoop / Omnipicker to Omnipicker", f"{ik.SCOOP_CLEARANCE * 1e3:.0f} mm / {ik.HAND_CLEARANCE * 1e3:.0f} mm"))
    p(row("Torso tilt, waist shift", f"<= {np.degrees(ik.MAX_TORSO_TILT):.0f} deg, <= {ik.MAX_WAIST_SHIFT * 1e3:.0f} mm"))
    p(row("Chassis legs", "each one a pure turn or a pure translation (GDK relative_move)"))
    p("")
    p("## 5. Physics replay (replay.py)\n")
    import replay
    p(row("Item", "Value"))
    p(row("---", "---"))
    p(row("Joint speed arms / torso", f"{replay.MAX_JOINT_SPEED} / {replay.BODY_JOINT_SPEED} rad/s"))
    p(row("Chassis speed / turn", f"{replay.BASE_LIN_SPEED} m/s, {replay.BASE_YAW_SPEED} rad/s"))
    p(row("Chassis ramps", f"{replay.BASE_LIN_ACCEL} m/s2, {replay.BASE_YAW_ACCEL} rad/s2"))
    p(row("Servo gains", "estimates in replay.py, not AgiBot's controller: timings are not real-robot measurements"))
    p(row("Time step", f"{m.opt.timestep * 1e3:.0f} ms"))
    print("\n".join(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
