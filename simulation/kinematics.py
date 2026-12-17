"""Offline UR5e kinematics only. Never constructs a robot or a camera interface."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from core.devices import target, HANDS


def vec(s):
    return np.fromstring(s, sep=" ")


def origin(node):
    o = node.find("origin")
    pose = np.eye(4)
    if o is not None:
        pose[:3, 3] = vec(o.get("xyz", "0 0 0"))
        pose[:3, :3] = Rotation.from_euler("xyz", vec(o.get("rpy", "0 0 0"))).as_matrix()
    return pose


def mesh(path):
    # Read the URDF's lightweight STL hulls and two estimated finger meshes.
    if path.suffix == ".stl":
        binary = path.read_bytes()
        count = int.from_bytes(binary[80:84], "little")
        if len(binary) != 84 + 50 * count:
            raise ValueError("Invalid binary STL")
        tri = np.frombuffer(binary, dtype="3f4,(3,3)f4,u2", offset=84)["f1"]
        v, f = np.unique(tri.reshape(-1, 3).round(6), axis=0, return_inverse=True)
    elif path.suffix == ".obj":
        lines = [s.split() for s in path.read_text().splitlines() if s.strip()]
        v = np.array([s[1:4] for s in lines if s[0] == "v"], float)
        f = np.array([s[1:4] for s in lines if s[0] == "f"], int) - 1
    else:
        raise ValueError("Unsupported mesh")
    return dict(v=v.astype(float).round(6).ravel().tolist(), f=f.ravel().tolist())


class URKinematics:
    def __init__(self, config):
        self.config = config
        path = Path(config["urdf"])
        root = ET.parse(path).getroot()
        self.nodes, self.limits, self.names, self.geometry = [], [], [], {}
        slides = [root.find(f"joint[@name='{side}_finger_joint']/limit") for side in ("left", "right")]
        if any(j is None or float(j.get("lower")) != 0 for j in slides):
            raise ValueError("缺少从 0 开始的左右手指行程")
        self.travel = float(slides[0].get("upper"))
        if not self.travel > 0 or float(slides[1].get("upper")) != self.travel:
            raise ValueError("左右手指需要对称的有效行程")
        for joint in root.findall("joint"):
            kind = joint.get("type")
            name = joint.find("child").get("link")
            parent = joint.find("parent").get("link")
            axis = joint.find("axis")
            axis = None if axis is None else vec(axis.get("xyz"))
            if kind == "revolute":
                self.names.append(joint.get("name"))
                limit = joint.find("limit")
                self.limits.append([float(limit.get(k)) for k in ("lower", "upper")])
            self.nodes.append((name, parent, origin(joint), kind, axis))
        if len(self.names) != 6:
            raise ValueError("Expected a six-axis UR arm")
        self.lower, self.upper = np.array(self.limits).T
        for link in root.findall("link"):
            col = link.find("collision")
            if col is None or col.find("geometry/mesh") is None:
                continue
            file = (path.parent/col.find("geometry/mesh").get("filename")).resolve()
            if not file.is_relative_to(path.parent.resolve()):
                raise ValueError("Mesh outside model directory")
            self.geometry[link.get("name")] = dict(offset=origin(col).tolist(), **mesh(file))
        with np.load(Path(config["preview_pose"]), allow_pickle=False) as frame:
            joints = dict(zip(frame["joint_names"].tolist(), frame["qpos"]))
            self.q0 = np.array([joints[k] for k in self.names])
            self.grip0 = 1 - joints["left_finger_joint"]/self.travel
            poses = dict(zip(frame["link_names"].tolist(), frame["link_poses"]))
            reference = np.linalg.inv(poses["base"]) @ poses["tcp_link"]
        self.initial = self.forward(self.q0, self.grip0)["tcp_link"]
        self.fk_error_mm = float(np.linalg.norm(self.initial[:3, 3]-reference[:3, 3])*1000)
        if self.fk_error_mm > 2 or not np.allclose(self.initial[:3, :3], reference[:3, :3], atol=.01):
            raise ValueError("URDF 与记录的初始 TCP 不一致")
        # The reference recording validates the URDF as shipped. A workstation may
        # use a different active TCP, expressed relative to tool0.
        self.set_tcp(config["tcp_offset"])
        self.initial = self.forward(self.q0, self.grip0)["tcp_link"]

    def set_tcp(self, offset):
        for name, parent, fixed, _, _ in self.nodes:
            if name == "tcp" and parent == "tool0":
                fixed[:3, 3] = offset[:3]
                fixed[:3, :3] = Rotation.from_rotvec(offset[3:]).as_matrix()
                return
        raise ValueError("URDF 缺少 tool0 到 tcp 的固定变换")

    def forward(self, joints, grip):
        poses = {"base":np.eye(4)}
        values = iter(joints)
        for name, parent, fixed, kind, axis in self.nodes:
            pose = poses[parent] @ fixed
            if kind == "revolute":
                pose[:3, :3] = pose[:3, :3] @ Rotation.from_rotvec(axis * next(values)).as_matrix()
            elif kind == "prismatic":
                pose[:3, 3] += pose[:3, :3] @ axis * self.travel * (1 - grip)
            poses[name] = pose
        return poses

    def state(self, q, grip):
        poses = self.forward(q, grip)
        xyz = poses["tcp_link"][:3, 3]*1000
        return dict(q=q.tolist(), grip=grip, xyz=xyz.tolist(),
                    tcp_quat=Rotation.from_matrix(poses["tcp_link"][:3, :3]).as_quat().tolist(),
                    poses={k:m.tolist() for k,m in poses.items() if k in self.geometry or k=="tool0"})

    def step(self, joints, grip, action, step):
        q = np.array(joints, float)
        if q.shape != (6,) or not np.all(np.isfinite(q)) or (q < self.lower).any() or (q > self.upper).any():
            raise ValueError("关节值无效")
        now = self.forward(q, grip)["tcp_link"]
        goal = target(now, action, step, self.config)
        if action in HANDS:
            return self.state(q, float(action=="close"))

        def residual(values):
            tcp = self.forward(values, grip)["tcp_link"]
            rot = Rotation.from_matrix(goal[:3,:3].T @ tcp[:3,:3]).as_rotvec()
            return np.r_[tcp[:3,3]-goal[:3,3], rot]

        solution = least_squares(residual, q, bounds=(self.lower, self.upper), max_nfev=25, gtol=1e-11)
        if np.linalg.norm(solution.fun) > 1e-6 or np.max(np.abs(solution.x-q)) > .3:
            raise ValueError("当前位姿无邻近逆解")
        return self.state(solution.x, grip)
