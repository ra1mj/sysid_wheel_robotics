"""Convert only these pinned Torch archives, without unpickling code."""
import base64
import json
import xml.etree.ElementTree as ET
import hashlib
import http.client
from pathlib import Path
import urllib.request
import zipfile
import numpy as np

root = Path("data")
root.mkdir(exist_ok=True)
for i, sha in enumerate([
    "57b41f4bcbcf3b9c63b086954c5d6decd1932993",
    "6cc15bd75ae8cdde940ea0b1e5fa887b4a9d8c79",
    "84a73e34926cba4ebf2d9eb60ca8aeed485dfb4c",
    "88cfa27e7a4a41ae5923358aa5dbf921534193cb",
], 1):
    name = f"excitation_{i}"
    path = root / (name + ".pt")
    def matches(raw):
        return hashlib.sha1(b"blob %d\0" % len(raw) + raw).hexdigest() == sha

    if not path.exists() or not matches(path.read_bytes()):
        urls = [
            "https://raw.githubusercontent.com/iit-DLSLab/sim2real-robot-identification/"
            "253bf7ca53ca3519c20b58c27a8676a014441448/datasets/go2/" + path.name,
            "https://api.github.com/repos/iit-DLSLab/sim2real-robot-identification/git/blobs/" + sha,
        ]
        for url in urls:
            try:
                with urllib.request.urlopen(url, timeout=90) as response:
                    raw = response.read()
                if url == urls[1]:
                    raw = base64.b64decode(json.loads(raw)["content"])
                if matches(raw):
                    path.write_bytes(raw)
                    break
            except (OSError, ValueError, http.client.HTTPException) as error:
                print(error)
        else:
            raise RuntimeError(f"Could not retrieve verified {path}")
    with zipfile.ZipFile(path) as archive:
        t, q, v, command, target_v = [
            np.frombuffer(archive.read(f"{name}/data/{j}"), "<f4").reshape(4800, -1)
            for j in range(5)]
        if target_v.any():
            raise ValueError("Expected position-only commands")
        np.savetxt(path.with_suffix(".csv"), np.hstack([t, q, v, command]),
                   delimiter=",", fmt="%.9g")

# A documented control experiment with identical initial values at all joints.
tree = ET.parse("go2.xml")
for joint in tree.findall(".//worldbody//joint"):
    joint.attrib.update(damping="0.2", armature="0.02", frictionloss="0.3")
tree.write(root / "uniform.xml")
