"""Paired ground-contact smoke tests with mjlab's CPU Warp backend."""

import math
from pathlib import Path

import mujoco as mj
import numpy as np
import torch
from mjlab.sim import MujocoCfg, Simulation, SimulationCfg

# Angle commands in rad and rolling speeds in rad/s. All other targets stay
# at the standing keyframe (G1) or zero (mobile manipulators).
DRIVES = {
    "g1": ("right_elbow_joint", [], []),
    "luna": (
        "Joint3_R_ctrl",
        [p + "_wheel_joint_2_ctrl" for p in ("front_left", "front_right", "rear_left", "rear_right")],
        [-1, 1, -1, 1],
    ),
    "galbot": ("left_arm_joint4", [f"wheel{i}_joint" for i in range(1, 5)], [-1, -1, 1, 1]),
}


def check(name, path, out):
    """Run 2 s of settling and 2 s of excitation against an idle twin."""
    model = mj.MjModel.from_xml_path(str(path))
    if model.jnt_type[0] != mj.mjtJoint.mjJNT_FREE:
        raise ValueError("Ground test requires a floating base")
    (floor,) = np.flatnonzero(model.geom_type == mj.mjtGeom.mjGEOM_PLANE)
    arm_name, wheel_names, signs = DRIVES[name]
    arm = model.actuator(arm_name).id
    q_arm = model.jnt_qposadr[model.actuator_trnid[arm, 0]]
    wheels = [model.actuator(s).id for s in wheel_names]
    signs = np.asarray(signs)
    dt, steps = 0.002, 1000
    cfg = SimulationCfg(
        nconmax=160,
        njmax=640,
        mujoco=MujocoCfg(timestep=dt, integrator="implicitfast", iterations=15, ls_iterations=12),
    )
    sim = Simulation(num_envs=2, cfg=cfg, model=model, device="cpu")
    if model.nkey:
        sim.data.qpos[:] = torch.as_tensor(model.key_qpos[0])
        sim.data.ctrl[:] = torch.as_tensor(model.key_ctrl[0])

    # CPU views alias the underlying Warp buffers. Copy the state at every step.
    q, v, u = (getattr(sim.data, s).numpy() for s in ("qpos", "qvel", "ctrl"))
    data = sim.wp_data
    geom, ids, efc = (getattr(data.contact, k).numpy() for k in ("geom", "worldid", "efc_address"))
    initial = q[:, :3].copy()
    trace = np.empty((steps * 2, 2, 7))
    for i in range(2 * steps):
        phase = math.pi * max(i - steps, 0) / steps
        u[1, arm] = u[0, arm] + 0.08 * math.sin(2 * phase)
        if wheels:
            u[1, wheels] = signs * math.sin(phase) ** 2
        sim.step()
        if (
            not np.isfinite(q).all()
            or not np.isfinite(v).all()
            or data.overflow.numpy().any()
            or not np.allclose(data.time.numpy(), dt * (i + 1), atol=1.0e-4, rtol=0)
        ):
            raise RuntimeError(f"{name}: invalid state, overflow or reset at step {i + 1}")
        # Only active floor contacts count, not self-contacts or speculative pairs.
        n = int(data.nacon.numpy()[0])
        touching = (geom[:n] == floor).any(axis=1) & (efc[:n, 0] >= 0)
        contacts = np.bincount(ids[:n][touching], minlength=2)
        trace[i, :, :3] = q[:, :3]
        trace[i, :, 3] = np.degrees(2 * np.arcsin(np.minimum(1.0, np.linalg.norm(q[:, 4:6], axis=1))))
        trace[i, :, 4] = contacts
        trace[i, :, 5] = q[:, q_arm]
        trace[i, :, 6] = u[:, arm]

    # XYZ and arm angle differences subtract both residual post-settle drift
    # and any common gravity sag. Report the actual trajectories separately.
    motion = trace[steps - 1 :]
    difference = motion[:, 1] - motion[:, 0]
    dx, dy = (difference[-1] - difference[0])[:2]
    summary = {
        "name": name,
        "nv": model.nv,
        "nu": model.nu,
        "settle_s": steps * dt,
        "motion_s": steps * dt,
        "settle_dz_m": motion[0, 1, 2] - initial[1, 2],
        "idle_xy_m": np.linalg.norm(motion[-1, 0, :2] - motion[0, 0, :2]),
        "dx_m": dx,
        "dy_m": dy,
        "peak_tilt_deg": trace[:, :, 3].max(),
        "min_floor_contacts": int(motion[:, :, 4].min()),
        "arm": arm_name,
        "arm_peak_rad": np.abs(difference[:, 5]).max(),
        "arm_rmse_rad": np.sqrt(np.mean((difference[1:, 5] - difference[1:, 6]) ** 2)),
    }
    columns = ["time"] + [
        f"{side}_{k}"
        for side in ("idle", "active")
        for k in ("x", "y", "z", "tilt_deg", "contacts", "arm_rad", "target_rad")
    ]
    np.savetxt(
        Path(out) / "ground.csv",
        np.column_stack((dt * np.arange(1, 2 * steps + 1), trace.reshape(len(trace), -1))),
        fmt="%.10g",
        delimiter=",",
        header=",".join(columns),
        comments="",
    )
    if (
        not np.isfinite(trace).all()
        or summary["peak_tilt_deg"] > 10
        or np.max(np.abs(trace[:, :, 2] - initial[:, 2])) > 0.05
        or summary["min_floor_contacts"] < 2
        or summary["idle_xy_m"] > 0.02
        or not 0.025 < summary["arm_peak_rad"] < 0.15
        or summary["arm_rmse_rad"] > 0.03
        or (wheels and not (0.02 < dx < 0.25 and abs(dy) < 0.02))
        or (not wheels and np.hypot(dx, dy) > 0.02)
    ):
        raise RuntimeError(f"Ground test outside expected envelope: {summary}")
    return summary
