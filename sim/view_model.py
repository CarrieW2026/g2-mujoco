"""Open the interactive MuJoCo viewer on the model as the environment builds it (layout, tool, workcell
options), with the robot at its start place in the reset pose. Nothing moves and nothing is planned:
this is for looking at the inputs before a simulation.

    LAYOUT=revE G2_TOOL=revb2_s320 .venv/Scripts/python view_model.py

Viewer: left drag turns the view, right drag moves it, scroll zooms, double-click selects a body; the
left panel's Rendering tab shows or hides groups (group 3 = the official collision hulls) and its Joint
tab moves any joint by hand.
"""
from __future__ import annotations

import os

import mujoco
import mujoco.viewer
import numpy as np

import g2_model
import ik


def main() -> None:
    if not g2_model.DEST_BOX["on"] and os.environ.get("HOPPER_OVERHEAD", "1") == "1":
        g2_model.BAIL["on"] = g2_model.JIB["on"] = True     # as plan_scoop.py has them; HOPPER_OVERHEAD=0 leaves them out
    m = g2_model.build_model()
    d = mujoco.MjData(m)
    x, y, yaw = (float(v) for v in os.environ.get("START_POSE_IN", g2_model.START_POSE_DEFAULT).split(","))
    q = {"base_x": x * g2_model.IN, "base_y": y * g2_model.IN, "base_yaw": np.radians(yaw), **ik.RESET_POSE}
    for name, value in q.items():
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid >= 0:
            d.qpos[m.jnt_qposadr[jid]] = value
    m.opt.gravity[:] = 0          # hold the posture while looking (no actuators in this model)
    mujoco.mj_forward(m, d)
    print(f"layout {g2_model.LAYOUT}, tool {g2_model.TOOL}, start {x}, {y} in, heading {yaw} deg")
    mujoco.viewer.launch(m, d)


if __name__ == "__main__":
    main()
