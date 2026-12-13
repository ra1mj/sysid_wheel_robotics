"""Fixed-base Gento Luna V3.0 with 615 mm M6S Lite arms, no wrist cameras or tools.

Official simulation resource: https://docs.gentorobotics.ai/resources/downloads/
The manufacturer distributes a RAR. Only the pinned URDF is read and no
vendor material is bundled. The unmeasured drives below are synthetic.
"""

import hashlib
import http.client
import shutil
import subprocess
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

CACHE = Path(__file__).resolve().parents[1] / "data/mjlab/mobile"
FILE_ID = "1TI9ym7_AgNV4ooiP4G5pZF_GJTMXukRV"
ARCHIVE_SHA = "f88f273c902f637849d98b9e59eafabae4d923445b7326941ca234ee5b86bbc2"
URDF_SHA = "dbbc524a9bf6fe4cc16f393870fca071f142b33f23b528d94e8fcd33e492422b"
DIR = "Gento Luna_V3.0_M6SLite_615"
MEMBER = f"{DIR}/urdf/{DIR}.urdf"


def _urdf(root):
    file = root / "luna.urdf"
    archive = root / "luna.rar"
    if not file.exists():
        if not archive.exists():
            for url in (
                f"https://drive.usercontent.google.com/download?id={FILE_ID}&export=download&confirm=t",
                f"https://drive.google.com/uc?export=download&id={FILE_ID}",
            ):
                try:
                    with urllib.request.urlopen(url, timeout=30) as stream:
                        data = stream.read(26_539_948)
                    if hashlib.sha256(data).hexdigest() == ARCHIVE_SHA:
                        archive.write_bytes(data)
                        break
                except (OSError, http.client.HTTPException):
                    continue
            else:
                raise RuntimeError(
                    f"Download https://drive.google.com/file/d/{FILE_ID}/view to {archive} "
                    f"or place the original {MEMBER} at {file}."
                )
        if hashlib.sha256(archive.read_bytes()).hexdigest() != ARCHIVE_SHA:
            raise ValueError(f"Unexpected Gento Luna RAR hash at {archive}")
        # Only stream the single URDF, without unpacking any other members.
        for name, args in (
            ("bsdtar", ["-xOf"]),
            ("unrar", ["p", "-inul"]),
            ("7zz", ["x", "-so"]),
            ("7z", ["x", "-so"]),
        ):
            if exe := shutil.which(name):
                result = subprocess.run(
                    [exe, *args, str(archive), MEMBER], capture_output=True, check=False
                )
                if result.returncode == 0 and hashlib.sha256(result.stdout).hexdigest() == URDF_SHA:
                    file.write_bytes(result.stdout)
                    break
        else:
            raise RuntimeError(f"Extract {MEMBER} manually into {file}, or install bsdtar / unrar / 7z")
    raw = file.read_bytes()
    if hashlib.sha256(raw).hexdigest() != URDF_SHA:
        raise ValueError(f"Unexpected Luna V3.0 M6S Lite 615 URDF at {file}")
    return ET.fromstring(raw)


def _joint(body, source, actuators):
    name = source.get("name").replace(" ", "_")
    limit = source.find("limit")
    span = f"{limit.get('lower')} {limit.get('upper')}"
    wheel = "wheel_joint" in name
    rolling = wheel and name.endswith("_2")
    # Servo gains, rotor inertia, damping and friction are test choices, not
    # manufacturer data. The eight wheel effort limits are zero in the URDF.
    if wheel:
        kp, kv, armature, damping, friction = 16, 0.8, 0.005, 0.04, 0.02
    elif "_Leg_" in name:
        kp, kv, armature, damping, friction = 1800, 120, 0.08, 0.4, 0.08
    elif name.startswith("Head_"):
        kp, kv, armature, damping, friction = 90, 4, 0.02, 0.15, 0.03
    else:
        kp, kv, armature, damping, friction = 80, 3, 0.01, 0.15, 0.03
    ET.SubElement(
        body,
        "joint",
        name=name,
        type="hinge",
        axis=source.find("axis").get("xyz"),
        range=span,
        armature=str(armature),
        damping=str(damping),
        frictionloss=str(friction),
    )
    effort = "4" if wheel else limit.get("effort")
    control = "-6.28 6.28" if rolling else span
    actuator = ET.SubElement(
        actuators,
        "velocity" if rolling else "position",
        joint=name,
        name=name + "_ctrl",
        kv=str(kv),
        gear="1",
        ctrlrange=control,
        forcerange=f"-{effort} {effort}",
    )
    if not rolling:
        actuator.set("kp", str(kp))


def prepare(root=CACHE) -> Path:
    """Write a mesh-free MJCF preserving every original rigid body and movable joint."""
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    source = _urdf(root)
    model = ET.Element("mujoco", model=source.get("name").replace(" ", "_"))
    model.append(ET.Comment("Gento Luna V3.0 M6S Lite 615. Fixed base, synthetic servos, no contact."))
    ET.SubElement(model, "compiler", angle="radian", eulerseq="XYZ")
    ET.SubElement(model, "option", timestep="0.002", integrator="implicitfast")
    world = ET.SubElement(model, "worldbody")
    drives = ET.SubElement(model, "actuator")
    links = {link.get("name"): link for link in source.findall("link")}

    def build(parent, name, joint=None):
        body = ET.SubElement(parent, "body", name=name.replace(" ", "_"))
        if joint is not None:
            pose = joint.find("origin")
            body.attrib.update(pos=pose.get("xyz"), euler=pose.get("rpy"))
        # All source inertia tensors are specified in link-aligned coordinates.
        # The two fixed TCP frames are massless and need no <inertial>.
        inertia = links.pop(name).find("inertial")
        mass = inertia.find("mass").get("value")
        if float(mass):
            origin = inertia.find("origin")
            if origin.get("rpy") != "0 0 0":
                raise ValueError(f"Unexpected inertia-frame rotation for {name}")
            tensor = inertia.find("inertia")
            fields = ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
            ET.SubElement(
                body,
                "inertial",
                mass=mass,
                pos=origin.get("xyz"),
                fullinertia=" ".join(tensor.get(key) for key in fields),
            )
        if joint is not None and joint.get("type") == "revolute":
            _joint(body, joint, drives)
        for child in source.findall("joint"):
            if child.find("parent").get("link") == name:
                build(body, child.find("child").get("link"), child)

    build(world, "base_Link")
    if links or len(drives) != 30:
        raise ValueError("Luna conversion did not cover all links and movable joints")
    ET.indent(model)
    path = root / "luna.xml"
    ET.ElementTree(model).write(path, encoding="utf-8", xml_declaration=True)
    return path


def prepare_ground(root=CACHE) -> Path:
    """Floating base and four approximate tires for a short contact test.

    OEM wheel_Link_2 STLs have max hypot(x,y)=0.070000005 m. On each,
    vertices at radius >=0.0699999 m span z=[-0.021, +0.021] m.
    The proxy cylinders model only the outer tread, not hubs or sidewalls.
    Axes align with link Z. Left/right signs for +X motion are -/+.
    Keep the URDF's finite wheel ranges and use short forward/reverse tests.
    """
    model = ET.parse(prepare(root))
    world = model.find("worldbody")
    base = world.find("body")
    ET.SubElement(base, "freejoint", name="floating_base")
    ET.SubElement(world, "geom", name="floor", type="plane", size="0 0 0.1")
    for body in base.iter("body"):
        if body.get("name").endswith("wheel_Link_2"):
            ET.SubElement(
                body,
                "geom",
                type="cylinder",
                size="0.07 0.021",
                name=body.get("name") + "_tread",
                contype="0",
                conaffinity="1",
                friction="1 0.005 0.0001",
            )
    ET.indent(model)
    path = Path(root) / "luna_ground.xml"
    model.write(path, encoding="utf-8", xml_declaration=True)
    return path
