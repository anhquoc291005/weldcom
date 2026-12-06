"""Build reproducible SR5 report figures and FK/Jacobian examples.

The IK samples are existing MoveIt/KDL outputs, not a new IK implementation.
Run with a Python environment containing numpy and mujoco; use MUJOCO_GL=egl
for offscreen rendering. No existing simulation results are changed.
"""
from pathlib import Path
import csv
import json
import struct
import xml.etree.ElementTree as ET
import zlib

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent
PROJECT = ROOT.parent
OUT = ROOT / "results"


def rotation(axis, angle):
    x, y, z = axis
    K = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + np.sin(angle)*K + (1-np.cos(angle))*(K@K)


def load_chain():
    robot = ET.parse(PROJECT / "trajectory/v_path/generated/sr5_torch.urdf").getroot()
    result = []
    for i in range(1, 7):
        j = robot.find(f"joint[@name='joint{i}']")
        assert j is not None
        assert np.allclose(np.fromstring(j.find("origin").get("rpy"), sep=" "), 0)
        result.append((np.fromstring(j.find("origin").get("xyz"), sep=" "),
                       np.fromstring(j.find("axis").get("xyz"), sep=" ")))
    return result


def fk_jacobian(chain, q, tool_z=0.):
    T = np.eye(4)
    axes, points = [], []
    for angle, (xyz, axis) in zip(q, chain):
        A = np.eye(4)
        A[:3, 3] = xyz
        T = T@A
        points.append(T[:3, 3].copy())
        axes.append(T[:3, :3]@axis)
        A = np.eye(4)
        A[:3, :3] = rotation(axis, angle)
        T = T@A
    A = np.eye(4)
    A[2, 3] = tool_z
    T = T@A
    J = np.column_stack([np.r_[np.cross(a, T[:3, 3]-p), a]
                         for a, p in zip(axes, points)])
    return T, J


def png(path, pixels):
    pixels = np.asarray(pixels, dtype=np.uint8)
    h, w, _ = pixels.shape
    def chunk(kind, payload):
        return struct.pack(">I", len(payload))+kind+payload+struct.pack(">I", zlib.crc32(kind+payload)&0xffffffff)
    scan = b"".join(b"\x00"+row.tobytes() for row in pixels)
    path.write_bytes(b"\x89PNG\r\n\x1a\n"+
                     chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))+
                     chunk(b"IDAT", zlib.compress(scan))+chunk(b"IEND", b""))


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    chain = load_chain()
    model = mujoco.MjModel.from_xml_path(str(PROJECT / "simulation/mujoco/generated/sr5_robot_only.xml"))
    data = mujoco.MjData(model)
    q = np.deg2rad([0, 30, -60, 0, -90, 0])
    data.qpos[:] = q
    mujoco.mj_forward(model, data)
    T, J = fk_jacobian(chain, q)
    flange = model.body("xMateSR5_link6").id
    jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    mujoco.mj_jacBody(model, data, jp, jr, flange)
    errors = {
        "fk_position_difference_m": float(np.max(np.abs(T[:3, 3]-data.xpos[flange]))),
        "fk_rotation_matrix_difference": float(np.max(np.abs(T[:3, :3]-data.xmat[flange].reshape(3, 3)))),
        "jacobian_difference": float(np.max(np.abs(J-np.vstack([jp, jr])))),
    }
    assert max(errors.values()) < 1e-10, errors
    qlog = np.loadtxt(PROJECT / "trajectory/v_path/results/trajectory.csv", delimiter=",", skiprows=1)
    targets = np.loadtxt(PROJECT / "trajectory/v_path/generated/targets.csv", delimiter=",", skiprows=1)
    scene = json.loads((PROJECT / "trajectory/v_path/generated/scene.json").read_text())
    assert len(qlog) == len(targets) and np.allclose(qlog[:, 0], targets[:, 0])
    rows = []
    indices = [0, int(np.argmin(np.abs(qlog[:, 0]-scene["corner_time_s"]))), len(qlog)-1]
    for name, index in zip("ABC", indices):
        Ti, Ji = fk_jacobian(chain, qlog[index, 1:], tool_z=.18)
        rows.append({"point": name, "sample_index": index, "time_s": float(qlog[index, 0]),
                     "q_rad": qlog[index, 1:].tolist(), "q_deg": np.rad2deg(qlog[index, 1:]).tolist(),
                     "tcp_target_m": targets[index, 1:4].tolist(), "tcp_fk_m": Ti[:3, 3].tolist(),
                     "position_error_mm": float(np.linalg.norm(Ti[:3, 3]-targets[index, 1:4])*1000)})
    report = {
        "source": "URDF direct transform product; compared with native MuJoCo FK and Jacobian",
        "mujoco_version": mujoco.__version__, "q_example_deg": np.rad2deg(q).tolist(),
        "T_base_flange": T.tolist(), "J_base_flange_v_omega": J.tolist(),
        "zero_pose_flange_m": fk_jacobian(chain, np.zeros(6))[0][:3, 3].tolist(),
        "checks": errors, "passed": True,
        "ik_samples_source": "Existing trajectory/v_path/results/trajectory.csv from MoveIt/KDL; no new IK run",
        "V_path_IK_samples": rows,
    }
    (OUT / "numerical_examples.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    with (OUT / "V_path_ABC.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["point", "time_s", *[f"q{i}_deg" for i in range(1, 7)], "fk_error_mm"])
        for row in rows:
            writer.writerow([row["point"], row["time_s"], *row["q_deg"], row["position_error_mm"]])

    # Render the actual MJCF model; colors and axis glyphs aid link identification.
    colors = [[.45,.52,.60,1], [.65,.42,.82,1], [.18,.48,.77,1], [.12,.66,.58,1],
              [.94,.57,.21,1], [.48,.36,.78,1], [.47,.57,.68,1]]
    for i, color in enumerate(colors):
        name = "xMateSR5_base" if i == 0 else f"xMateSR5_link{i}"
        gid = model.geom(name+"_visual_0").id
        model.geom_rgba[gid] = color
    model.vis.global_.offwidth, model.vis.global_.offheight = 1400, 1000
    option = mujoco.MjvOption()
    option.geomgroup[3] = 0
    option.flags[mujoco.mjtVisFlag.mjVIS_JOINT] = True
    option.label = mujoco.mjtLabel.mjLABEL_JOINT
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [.30, .025, .42]
    camera.distance, camera.azimuth, camera.elevation = 1.65, 135, -20
    with mujoco.Renderer(model, height=1000, width=1400) as renderer:
        renderer.update_scene(data, camera=camera, scene_option=option)
        png(OUT / "simulation/mujoco_links.png", renderer.render())
    print(json.dumps({"checks": errors, "T_base_flange": T.tolist(), "V_path_IK_samples": rows}, indent=2))


if __name__ == "__main__":
    main()
