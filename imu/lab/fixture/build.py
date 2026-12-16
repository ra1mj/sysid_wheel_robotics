# /// script
# requires-python = ">=3.10"
# dependencies = ["manifold3d==3.5.5", "numpy>=1.26,<3", "trimesh==4.12.2", "networkx>=3.2", "scipy>=1.13"]
# ///
"""Generate the WT931C fixture in print orientation. Millimetres, right-handed axes."""

import argparse
from itertools import pairwise, permutations, product
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection, Mesh, OpType
from manifold3d import Manifold as M
from scipy.spatial import ConvexHull

R = 58.0
WALL = 2.4
SEAT = 30.8
BOTTOM, TOP = 4.0, 5.0
PLUG_WIDTH, PLUG_HALF_HEIGHT = 23, 7
PIN_X, PIN_Y = 20.5, 6
ROOT2 = np.sqrt(2)
TRAIN = [
    "+Z",
    "13",
    "22",
    "7",
    "+Y",
    "17",
    "23",
    "14",
    "-X",
    "18",
    "24",
    "9",
    "-Y",
    "10",
    "21",
    "12",
    "-Z",
    "8",
    "19",
    "15",
    "+X",
    "16",
    "20",
    "11",
]
CHECK = ["+Z", "9", "20", "11", "+X", "15", "+Y", "8", "23", "17"]


def unit(v):
    return np.array(v) / np.linalg.norm(v)


def directions():
    """Keys are labels on the UPWARD face, including the two reserved faces."""
    for axis, vector in zip("XYZ", np.eye(3)):
        yield "+" + axis, vector
        yield "-" + axis, -vector
    i = 7
    for axis in range(3):
        for signs in product((1, -1), repeat=2):
            yield str(i), unit(np.insert(signs, axis, 0))
            i += 1
    labels = ("A", "19", "20", "21", "22", "23", "24", "B")
    for label, signs in zip(labels, product((1, -1), repeat=3)):
        yield label, unit(signs)


NORMALS = dict(directions())


def vertices(r):
    xyz = (r, (ROOT2 - 1) * r, (ROOT2 - 1) * r)
    return np.array(
        [
            np.multiply(p, s)
            for p in sorted(set(permutations(xyz)))
            for s in product((1, -1), repeat=3)
        ]
    )


def box(x, y, z, center):
    return M.cube((x, y, z), center=True).translate(center)


def join(items):
    return M.batch_boolean(items, OpType.Add)


def frame(n):
    up = (0, 0, 1) if abs(n[2]) < 0.99 else (0, 1, 0)
    u = unit(np.cross(up, n))
    return np.column_stack((u, np.cross(n, u), n))


# Original single-stroke glyphs. The baseline distinguishes a rotated 9.
GLYPHS = {
    "0": ["02860"],
    "1": ["371", "02"],
    "2": ["685302"],
    "3": ["6820", "35"],
    "4": ["635", "82"],
    "5": ["863520"],
    "6": ["8630253"],
    "7": ["680"],
    "8": ["02860", "35"],
    "9": ["536820"],
    "A": ["0abhc2", "35"],
    "B": ["06defgiju0", "3g"],
    "X": ["08", "26"],
    "Y": ["648", "41"],
    "Z": ["6802"],
    "+": ["35", "71"],
    "-": ["35"],
}


def lettering(label, h, n):
    """A compact vector alphabet with a stroke width above two nozzle widths."""

    def point(k):
        detail = {
            "a": (-0.31, 0.29),
            "b": (-0.13, 0.5),
            "h": (0.13, 0.5),
            "c": (0.31, 0.29),
            "d": (0.12, 0.5),
            "e": (0.29, 0.34),
            "f": (0.29, 0.17),
            "g": (0.12, 0),
            "i": (0.31, -0.16),
            "j": (0.31, -0.34),
            "u": (0.13, -0.5),
        }
        if k in detail:
            return np.array(detail[k]) * h
        return np.array([(int(k) % 3 - 1) * 0.31, int(k) // 3 * 0.5 - 1 / 2]) * h

    polys = []
    width = 0.98 * h
    for i, ch in enumerate(label):
        offset = [(i - (len(label) - 1) / 2) * width, 0]
        for path in GLYPHS[ch]:
            for a, b in pairwise(path):
                p, q = point(a) + offset, point(b) + offset
                t = unit(q - p) * (0.54 if abs(n[2]) < 0.99 else 0.6)
                d = np.array([-t[1], t[0]])
                polys.append([p - t - d, q + t - d, q + t + d, p - t + d])
    if label.isnumeric():
        w, y = (len(label) - 1) * width / 2 + h * 0.36, -h / 2 - 3.55
        polys.append([[-w, y], [w, y], [w, y + 1.1], [-w, y + 1.1]])
    if abs(n[2]) > 0.99:
        ink = CrossSection.batch_boolean([CrossSection([p]) for p in polys], OpType.Add)
        return ink.extrude(1.2).translate((0, 0, -0.6))

    # Widen the groove towards the seam to avoid islands or long unsupported
    # lips. At most 0.36 mm outward growth per 0.2 mm layer on sloped faces.
    sign = -1 if n[2] < 0 else 1
    c, s = abs(n[2]), np.hypot(*n[:2])
    rise = 1.8 if c else 1.0
    slope = (s + rise * c) / (rise * s - c)
    depth = 0.36 if c else 0.6
    shift = depth * (slope + c / s) / 2
    layers = [
        (-depth, shift),
        (0.1, shift - (depth + 0.1) * slope),
        (0.1, shift - (depth + 0.1) * c / s),
    ]
    return join(
        [
            M.hull_points(
                np.array(
                    [[x, y + sign * offset, z] for z, offset in layers for x, y in poly]
                )
            )
            for poly in polys
        ]
    )


def exterior():
    pts = vertices(R)
    shell = M.hull_points(pts) - M.hull_points(vertices(R - WALL))
    cuts = []
    for label, n in NORMALS.items():
        basis = frame(n)
        center = n * (pts @ n).max()
        x, y, h = 0, 1.2 if label.isnumeric() else 0, 10
        if not n[2]:
            y = 11.5
            if label[-1] in "XY":
                # Four recessed tape lands. No tape crosses an engraved axis.
                # Chamfer both ends of the recess so the outer wall grows
                # by one layer height per layer at the lip.
                land = M.hull_points(
                    np.array(
                        [
                            (x, sign * (17 + z), z)
                            for x in (-20.5, 0.5)
                            for sign in (-1, 1)
                            for z in (-0.6, 0.6)
                        ]
                    )
                )
                cuts.append(land.transform(np.column_stack((basis, center))))
                x = 11
        elif label == "B":
            y, h = -12.8, 7.2
            # Cable drops in from the open seam. No threading through a plug-sized hole.
            cuts.append(
                M.cylinder(12, 6, circular_segments=64, center=True).transform(
                    np.column_stack((basis, center))
                )
            )
            cuts.append(box(7.2, 23, 40, (0, -52, center[2] + 20)).rotate((0, 0, -45)))
        glyph = lettering(label, h, n).translate((x, y, 0))
        cuts.append(glyph.transform(np.column_stack((basis, center))))
    return shell - join(cuts)


def carrier(lower, sample=False):
    """Solid pedestal for sparse infill. Crop both ends for a short fit test."""
    depth = 9 if sample else R - 1.6
    base = -depth if lower else 0
    block = box(36, 36, depth, (0, 0, base + depth / 2))
    for x in (-PIN_X, PIN_X):
        block += M.cylinder(depth, 5, circular_segments=56).translate((x, PIN_Y, base))
        if lower:
            pin = M.cylinder(3.55, 3, circular_segments=48).translate((x, PIN_Y, -0.2))
            pin += M.cylinder(0.8, 3, 2.2, 48).translate((x, PIN_Y, 3.2))
            block += pin
        else:
            bore = M.cylinder(5, 3.3, circular_segments=48).translate((x, PIN_Y, -0.2))
            bore += M.cylinder(0.8, 4.1, 3.3, 48).translate((x, PIN_Y, -0.1))
            block -= bore
    # Open relief for the plug and both ends of the housing. Keep the four corners.
    seat = box(SEAT, SEAT, BOTTOM + TOP, (0, 0, (TOP - BOTTOM) / 2))
    for sign in (-1, 1):
        seat += box(PLUG_WIDTH, 9, PLUG_HALF_HEIGHT * 2, (0, sign * 18, 0))
    return block - seat


def tongue():
    """Short tapered guide behind each axial wall. Printed from a 45 degree ramp."""
    profile = [
        (55.9, -5),
        (55.9, -0.3),
        (55.25, -0.3),
        (55.25, 2.6),
        (54.7, 3.2),
        (53.25, 3.2),
        (53.25, -2.35),
    ]
    return CrossSection([profile]).extrude(20).rotate((90, 0, 0)).translate((0, 10, 0))


def parts():
    surface = exterior()
    bottom = surface.trim_by_plane((0, 0, -1), 0) + carrier(True)
    # Leave a clearance step at the rim. Guides are not clips.
    for angle in range(0, 360, 90):
        bottom += tongue().rotate((0, 0, angle))
    lid = surface.trim_by_plane((0, 0, 1), 0) + carrier(False)
    return bottom, lid


def mesh(part):
    raw = part.simplify(0.0001).to_mesh()
    obj = trimesh.Trimesh(vertices=raw.vert_properties[:, :3], faces=raw.tri_verts)
    obj.update_faces(obj.nondegenerate_faces())
    obj.remove_unreferenced_vertices()
    return obj


def validate_contacts(lower, upper):
    """Check bearing faces on the exported STL pair in assembly coordinates."""
    lower.apply_translation([0, 0, -R])
    upper.apply_translation([0, 0, -R])
    upper.apply_scale([1, -1, -1])
    obj = trimesh.util.concatenate((lower, upper))
    assert len(TRAIN) == len(set(TRAIN)) == 24
    assert set(TRAIN) == set(NORMALS) - {"A", "B"}
    assert len(CHECK) == len(set(CHECK)) == 10 and set(CHECK) <= set(TRAIN)
    for order in (TRAIN, CHECK):
        for prev, curr in pairwise(order):
            # Two shared vertices on the upper faces give a shared edge below.
            p = vertices(R)
            mask = np.ones(len(p), dtype=bool)
            for label in (prev, curr):
                dots = p @ NORMALS[label]
                mask &= np.isclose(dots, dots.max())
            assert mask.sum() == 2, (prev, curr)
    bearing_areas = []
    margins = []
    exit_center = NORMALS["B"] * max(vertices(R) @ NORMALS["B"])
    exit_heights = []
    for label in TRAIN:
        down = -NORMALS[label]
        limit = max(vertices(R) @ down)
        dots = obj.vertices @ down
        assert abs(dots.max() - limit) < 1e-4, label
        on_table = np.abs(dots - limit) < 1e-4
        bearing = obj.faces[on_table[obj.faces].all(axis=1)]
        assert len(bearing), label
        area = obj.area_faces[on_table[obj.faces].all(axis=1)].sum()
        # The design origin is a geometric reference, not the actual centre of mass.
        points = obj.vertices[np.unique(bearing)] @ frame(down)[:, :2]
        hull = ConvexHull(points)
        margins.append(min(-hull.equations[:, -1]))
        bearing_areas.append(area)
        exit_heights.append((float(limit - exit_center @ down), label))
    assert min(bearing_areas) > 800 and min(margins) > 13
    print(
        f"24 bearing planes, min area {min(bearing_areas):.1f} mm², min margin {min(margins):.2f} mm"
    )
    print("Lowest B centre heights (mm, top label)", sorted(exit_heights)[:3])


def validate_layers(obj):
    """At 0.20 mm, each nontrivial section must touch the preceding layer."""
    surface = M(
        Mesh(
            np.array(obj.vertices, dtype=np.float32),
            np.array(obj.faces, dtype=np.uint32),
        )
    )
    assert not surface.is_empty()
    prev = surface.slice(0.1)
    for k in range(1, round(obj.bounds[1, 2] / 0.2)):
        section = surface.slice(0.1 + 0.2 * k)
        for contour in section.decompose():
            if contour.area() > 1e-5:
                assert (contour ^ prev).area() > 1e-6, (k + 1, contour.bounds())
        prev = section


def write(dest, name, solid, count):
    path = dest / (name + ".stl")
    obj = mesh(solid)
    obj.export(path)
    check = trimesh.load_mesh(path)
    pieces = check.split(only_watertight=False, repair=False)
    assert check.is_volume and len(pieces) == count, (
        name,
        check.is_volume,
        len(pieces),
    )
    assert all(p.is_volume and abs(p.bounds[0, 2]) < 1e-5 for p in pieces)
    validate_layers(check)
    print(path.name, check.extents.round(2), "mm", len(check.faces), "triangles")
    return check


def build(dest):
    dest.mkdir(parents=True, exist_ok=True)
    lower, upper = parts()
    assert (lower ^ upper).volume() < 1e-5
    # Nominal sensor plus a worst-case plug centred 1 mm below mid-height.
    occupied = box(30, 30, 8, (0, 0, 0)) + box(18, 25, 10, (0, -27.5, -1))
    assert ((lower + upper) ^ occupied).volume() < 1e-5
    sample = carrier(True, True).translate((-30, 0, 9)) + carrier(False, True).rotate(
        (180, 0, 0)
    ).translate((30, 0, 9))
    write(dest, "01-fit", sample, 2)
    base = write(dest, "02-base-B", lower.translate((0, 0, R)), 1)
    lid = write(dest, "03-lid-A", upper.rotate((180, 0, 0)).translate((0, 0, R)), 1)
    validate_contacts(base, lid)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path(__file__).with_name("build"))
    build(parser.parse_args().out)
