"""Pinned, dynamics-only model conversions. Original sources stay under data/."""

import base64
import hashlib
import http.client
import json
import xml.etree.ElementTree as ET
from pathlib import Path
from urllib.request import urlopen

CACHE = Path(__file__).resolve().parents[1] / "data/mjlab"
PIPER = ("agilexrobotics/agx_arm_urdf", "680fa925cd00db7e2628563d2edc5540963045de")
OPENARM = ("enactic/openarm_mujoco", "e7deadedb4efab16f7ae9dae0261bcefc726ae6e")


G1 = ("google-deepmind/mujoco_menagerie", "98a70c569c4c1b6da467a20012f766ee1f8dc521")
GALBOT = "GalaxyGeneralRobotics/galbot_one_golf_description", "2d496b053f0d4e9e2688f59fac66022f447226be"


def _get(source: tuple[str, str], name: str, sha: str) -> bytes:
    repo, revision = source
    path = CACHE / repo / revision / name

    def valid(data):
        return hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest() == sha

    if path.exists():
        data = path.read_bytes()
        if not valid(data):
            raise ValueError(f"Unexpected Git blob hash for {path}")
        return data
    urls = (
        f"https://raw.githubusercontent.com/{repo}/{revision}/{name}",
        f"https://api.github.com/repos/{repo}/git/blobs/{sha}",
    )
    for url in urls:
        try:
            with urlopen(url, timeout=45) as stream:
                data = stream.read()
            if url == urls[1]:
                data = base64.b64decode(json.loads(data)["content"])
            if valid(data):
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
                return data
        except (OSError, ValueError, KeyError, http.client.HTTPException):
            continue
    raise RuntimeError(f"Cannot download and verify {repo}@{revision}/{name}")


def _piper() -> ET.Element:
    _get(PIPER, "LICENSE", "601f56ad41b103897cd4227a2d1ea0594b389d08")
    urdf = ET.fromstring(
        _get(PIPER, "piper/urdf/piper_description.urdf", "1d33454c232b44dfd8f46343c5d4ad416648908e")
    )
    # This URDF is a serial chain with identity inertial-frame rotations.
    # Retain the original tensor entries and use fixed-axis URDF roll/pitch/yaw.
    model = ET.Element("mujoco", model="piper")
    model.append(
        ET.Comment(
            " Derived from agilexrobotics/agx_arm_urdf; see cached MIT LICENSE. "
            "Free-space conversion with synthetic joint and servo parameters. "
        )
    )
    ET.SubElement(model, "compiler", angle="radian", eulerseq="XYZ")
    ET.SubElement(model, "option", timestep="0.001", integrator="implicitfast")
    body = ET.SubElement(model, "worldbody")
    actuators = ET.SubElement(model, "actuator")
    for joint in urdf.findall("joint"):
        name = joint.get("name")
        link = joint.find("child").get("link")
        pose = joint.find("origin")
        body = ET.SubElement(body, "body", name=link, pos=pose.get("xyz"), euler=pose.get("rpy"))
        inertia = urdf.find(f"link[@name='{link}']/inertial")
        tensor = inertia.find("inertia")
        components = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        ET.SubElement(
            body,
            "inertial",
            pos=inertia.find("origin").get("xyz"),
            mass=inertia.find("mass").get("value"),
            fullinertia=" ".join(tensor.get(k) for k in components),
        )
        if joint.get("type") == "fixed":
            continue
        limit = joint.find("limit")
        span = limit.get("lower") + " " + limit.get("upper")
        effort = limit.get("effort")
        # The vendor URDF has no servo model. These are simulation settings,
        # not measurements or recommended controller gains.
        ET.SubElement(
            body,
            "joint",
            name=name,
            type="hinge",
            range=span,
            axis=joint.find("axis").get("xyz"),
            damping="0.2",
            armature="0.012",
            frictionloss="0.05",
        )
        ET.SubElement(
            actuators,
            "position",
            name=name + "_ctrl",
            joint=name,
            kp="80",
            kv="3",
            ctrlrange=span,
            forcerange=f"-{effort} {effort}",
        )
    return model


def _openarm() -> ET.Element:
    _get(OPENARM, "LICENSE", "cd7dbc7322787d3fe5e0c5e8d0cf8aafc1cc47cd")
    model = ET.Element("mujoco", model="openarm_v1_single")
    model.append(
        ET.Comment(
            " Copyright 2025 Enactic, Inc. Apache-2.0, see cached LICENSE. "
            "Modified to inline V1 components and remove mesh/contact data. "
        )
    )
    for file, sha in [
        ("common.xml", "f9c87d32b2fd95b9e61cb53be7f0bc28c6c6cb76"),
        ("single_arm.xml", "61b9b928fe12bffae848aeb647be548badc32479"),
        ("actuators/single_position.xml", "c4d4e2eb87332ee16988a81a8e2b8ed161014f16"),
    ]:
        model.extend(ET.fromstring(_get(OPENARM, "v1/components/" + file, sha)))
    model.find("compiler").attrib.pop("meshdir")
    model.find("option").attrib.pop("noslip_iterations")
    for parent in model.iter():
        for item in list(parent):
            if item.tag in ("asset", "geom", "contact") or item.get("class") in ("visual", "collision"):
                parent.remove(item)
    return model


def _g1():
    _get(G1, "unitree_g1/LICENSE", "62637c8d1416c57ef1aafdf0d4867502e96b9164")
    root = ET.fromstring(_get(G1, "unitree_g1/g1_mjlab.xml", "cdc0a56c976e5ec9d2c46a47c796e092dea0f9c2"))
    standard = ET.fromstring(_get(G1, "unitree_g1/g1.xml", "904684c4ffbed8008e9d00bec2831de9bc8a01b4"))
    world = root.find("worldbody")
    for body in world.iter("body"):
        if body.find("inertial") is None:
            raise ValueError("Cannot remove meshes without explicit inertials")
        for geom in body.findall("geom[@mesh]"):
            if geom.get("class") != "visual":
                raise ValueError("Unexpected collision mesh")
            body.remove(geom)
    root.remove(root.find("asset"))
    root.find("compiler").attrib.pop("meshdir")
    defaults = root.find("default/default[@class='g1']")
    defaults.remove(defaults.find("default[@class='visual']"))

    # Menagerie's mjlab variant deliberately omits drives and integrator.
    # Restore them from the ordinary 29-DoF model at the same revision.
    names = [j.get("name") for j in world.iter("joint")]
    if len(names) != 29 or names != [a.get("joint") for a in standard.find("actuator")]:
        raise ValueError("G1 actuator order mismatch")
    for tag in ("joint", "position"):
        defaults.append(standard.find(f"default/default[@class='g1']/{tag}"))
    for tag in ("option", "actuator", "keyframe"):
        root.append(standard.find(tag))
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.1")
    return root


def _galbot():
    _get(GALBOT, "LICENSE", "d645695673349e3947e8e5ae42332d0ac3164cd7")
    model = ET.fromstring(
        _get(GALBOT, "mjcf/galbot_one_golf.xml", "4876d538b870ec42766edd90c799490e8032b3a5")
    )
    model.remove(model.find("asset"))
    model.insert(
        0, ET.Comment("Derived from Galbot One Golf MJCF, Apache-2.0. Meshes and mesh contacts removed.")
    )
    for parent in model.iter():
        for geom in parent.findall("geom"):
            if geom.get("mesh"):
                parent.remove(geom)
            else:
                geom.attrib.pop("material", None)
    if len(model.findall(".//worldbody//geom[@type='sphere']")) != 40:
        raise ValueError("Unexpected passive roller geometry")
    return model


def prepare(name):
    from . import mobile

    if name == "luna":
        return mobile.prepare()
    model = {"piper": _piper, "openarm": _openarm, "g1": _g1, "galbot": _galbot}[name]()
    ET.indent(model)
    path = CACHE / f"{name}.xml"
    ET.ElementTree(model).write(path, encoding="utf-8", xml_declaration=True)
    return path
