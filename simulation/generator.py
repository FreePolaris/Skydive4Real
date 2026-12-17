"""Build a self-contained MuJoCo model from the selected arm, tool and task."""
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from simulation.cameras import views
from simulation.kinematics import URKinematics, origin
from simulation.scenes import layout, menu


def numbers(values):
    return " ".join(f"{v:.11g}" for v in values)


def pose(matrix):
    quat = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    return dict(pos=numbers(matrix[:3, 3]), quat=numbers(np.roll(quat, 1)))


def inertial(body, source):
    center = origin(source)
    tensor = source.find("inertia")
    xx, yy, zz, xy, xz, yz = (float(tensor.get("i" + k)) for k in ("xx", "yy", "zz", "xy", "xz", "yz"))
    rot = center[:3,:3]
    inertia = rot @ [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]] @ rot.T
    ET.SubElement(body, "inertial", pos=numbers(center[:3, 3]), mass=source.find("mass").get("value"),
                  fullinertia=numbers(inertia[[0,1,2,0,0,1],[0,1,2,1,2,2]]))


class Generator:
    def __init__(self, config, options):
        self.config, self.options = config, options
        self.kin = URKinematics(config)
        self.views = views(options, config)
        self.scenes = menu(options)
        self.urdf = ET.parse(config["urdf"]).getroot()
        self.links = {link.get("name"): link for link in self.urdf.findall("link")}
        self.joints = {j.find("child").get("link"): j for j in self.urdf.findall("joint")}

    def robot(self, root, assets, world):
        drives = ET.SubElement(root, "actuator")
        bodies = {"base": world}
        for link, parent, fixed, kind, axis in self.kin.nodes:
            body = bodies[link] = ET.SubElement(bodies[parent], "body", name=link,
                                                gravcomp="1", **pose(fixed))
            joint = self.joints[link]
            name = joint.get("name")
            finger = kind == "prismatic"
            if kind in ("revolute", "prismatic"):
                limit = joint.find("limit")
                bounds = limit.get("lower") + " " + limit.get("upper")
                ET.SubElement(body, "joint", name=name, type="slide" if finger else "hinge",
                              axis=numbers(axis), range=bounds, armature=".01" if finger else ".08")
                # PD drives with gravity compensation. No constraints attach loose objects.
                ET.SubElement(drives, "position", joint=name, name=name, ctrlrange=bounds,
                              kp="1400" if finger else "15000", dampratio="1",
                              forcerange="-30 30" if finger else "-150 150")
            mass = self.links[link].find("inertial")
            if mass is not None:
                inertial(body, mass)
            if link in self.kin.geometry:
                geom = self.kin.geometry[link]
                # Inline point clouds allow reloading generated XML without external mesh files.
                ET.SubElement(assets, "mesh", name=link, vertex=numbers(geom["v"]))
                ET.SubElement(body, "geom", name=link, type="mesh", mesh=link, contype="1",
                              conaffinity="6" if link != "base_link_inertia" else "4",
                              **pose(np.array(geom["offset"])), **(
                                  dict(mass=".065", friction="1.35 .004 .0001", condim="4",
                                       solref=".004 1", priority="2") if finger else {}))
            if link == "gripper_housing":
                half = np.fromstring(self.links[link].find("visual/geometry/box").get("size"), sep=" ")/2
                ET.SubElement(body, "geom", type="box", size=numbers(half), mass=".65",
                              contype="1", conaffinity="6")
            if link == "tool0":
                ET.SubElement(body, "geom", type="cylinder", size=".034 .046", pos="0 0 .046",
                              mass=".18", contype="1", conaffinity="6")
        for role, view in self.views.items():
            parent = world if role == "front" else bodies["tcp_link"]
            ET.SubElement(parent, "camera", name=role, fovy=str(view["fov"]), **pose(np.array(view["pose"])))

    def build(self, scene, seed, shuffle=False):
        spec = layout(self.options, scene, seed, shuffle)
        root = ET.Element("mujoco", model=f"ur5e_{scene}")
        ET.SubElement(root, "compiler", angle="radian", autolimits="true")
        ET.SubElement(root, "option", timestep=".002", integrator="implicitfast", cone="elliptic",
                      impratio="10", iterations="50", gravity="0 0 -9.81")
        defaults = ET.SubElement(root, "default")
        ET.SubElement(defaults, "geom", solref=".006 1", solimp=".95 .99 .001", friction=".85 .002 .0001")
        assets = ET.SubElement(root, "asset")
        world = ET.SubElement(root, "worldbody")
        self.robot(root, assets, world)
        table = spec["table"]
        ET.SubElement(world, "geom", name="table", type="box", pos="0 -.345 -.025",
                      size=numbers([table[0]/2, table[1]/2, .025]), contype="2", conaffinity="4")
        for obj in spec["objects"]:
            tray = obj["kind"] == "tray"
            body = ET.SubElement(world, "body", name=obj["name"], pos=numbers(obj["pos"]))
            if not tray:
                ET.SubElement(body, "freejoint", name=obj["name"])
            for part in obj["parts"]:
                rgba = [n/255 for n in bytes.fromhex(part["color"][1:])] + [1]
                ET.SubElement(body, "geom", type=part["kind"], pos=numbers(part["pos"]),
                              euler=numbers([0,0,part["angle"]]), size=numbers(part["size"]), rgba=numbers(rgba),
                              density="600", contype="4", conaffinity="7", **(
                                  dict(condim="6", friction=".92 .002 .0012") if obj["kind"] == "carrot" else {}))
        # Store the same home pose in the standalone scene as the live simulation.
        travel = self.kin.travel
        home = [*self.kin.q0, travel, travel]
        free = [x for item in spec["objects"] if item["kind"] != "tray" for x in (*item["pos"], 1, 0, 0, 0)]
        ET.SubElement(ET.SubElement(root, "keyframe"), "key", name="home",
                      qpos=numbers(home+free), ctrl=numbers(home))
        ET.indent(root)
        xml = ET.tostring(root, encoding="unicode")
        model = mujoco.MjModel.from_xml_string(xml)
        return model, spec, xml
