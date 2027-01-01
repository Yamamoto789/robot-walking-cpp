"""Package a static pose or motion clips from the C++ rig as glTF 2.0 with named pivots."""

import argparse
import json
import math
from pathlib import Path
import struct
import subprocess

# Metallic and roughness factors describe the surfaces independently of the
# CPU studio lights. Keep emissive sensors separate from reflective lenses.
FINISHES = {
    "paint": (0.0, 0.36),
    "metal": (0.65, 0.34),
    "frame": (0.22, 0.55),
    "rubber": (0.0, 0.74),
    "sensor": (0.0, 0.21),
}


def linear(c):
    v = c / 255
    return v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4


def material(rgb, finish):
    metallic, roughness = FINISHES[finish]
    color = [linear(c) for c in rgb]
    result = dict(name=finish, pbrMetallicRoughness=dict(
        baseColorFactor=color + [1], metallicFactor=metallic, roughnessFactor=roughness))
    if finish == "sensor":
        result["emissiveFactor"] = color
    return result



def animation_tracks(lines, doc, binary, add):
    """Share one timeline per clip and omit constant channels."""
    def floats(rows, kind):
        binary.extend(bytes(-len(binary) % 4))
        start = len(binary)
        for row in rows:
            if not all(map(math.isfinite, row)):
                raise ValueError("Invalid animation sample")
            binary.extend(struct.pack(f"<{len(row)}f", *row))
        view = add("bufferViews", dict(buffer=0, byteOffset=start, byteLength=len(binary)-start))
        spec = dict(bufferView=view, componentType=5126, count=len(rows), type=kind)
        if kind == "SCALAR":
            spec.update(min=list(rows[0]), max=list(rows[-1]))
        return add("accessors", spec)

    clips = {}
    for line in lines:
        fields = line.split()
        if fields[0] == "clip":
            tracks = {}
            clips[fields[1]] = (int(fields[2]), tracks)
            continue
        node = int(fields[0])
        pos = tuple(map(float, fields[1:4]))
        q = tuple(map(float, fields[4:8]))
        if len(fields) == 9:
            strength = float(fields[8])
            tracks.setdefault((node, "scale"), []).append((strength,) * 3)
        rotations = tracks.setdefault((node, "rotation"), [])
        # Equivalent quaternions have opposite signs. Keep adjacent keys
        # in the same hemisphere across the +/-180 degree heading seam.
        if rotations and sum(a*b for a, b in zip(q, rotations[-1])) < 0:
            q = tuple(-v for v in q)
        rotations.append(q)
        tracks.setdefault((node, "translation"), []).append(pos)

    doc["animations"] = []
    for name, (rate, tracks) in clips.items():
        count = len(next(iter(tracks.values())))
        timeline = floats([(i / rate,) for i in range(count)], "SCALAR")
        clip = dict(name=name, samplers=[], channels=[])
        for (node, path), rows in tracks.items():
            if len(rows) != count:
                raise ValueError("Inconsistent animation length")
            if all(row == rows[0] for row in rows):
                continue
            output = floats(rows, "VEC4" if path == "rotation" else "VEC3")
            clip["channels"].append(dict(sampler=len(clip["samplers"]),
                                         target=dict(node=node, path=path)))
            clip["samplers"].append(dict(input=timeline, output=output, interpolation="LINEAR"))
        doc["animations"].append(clip)


def convert(lines, motion=None):
    doc = dict(asset=dict(version="2.0", generator="Robot Walking"), scene=0,
               scenes=[dict(nodes=[0])], nodes=[], materials=[], meshes=[],
               bufferViews=[], accessors=[])
    binary = bytearray()

    def add(key, item):
        doc[key].append(item)
        return len(doc[key]) - 1

    def accessor(rows, kind):
        # Each view begins at a four-byte boundary, even after 16-bit indices.
        binary.extend(bytes(-len(binary) % 4))
        offset = len(binary)
        index = kind == "indices"
        for row in rows:
            binary.extend(struct.pack("<H" if index else "<3f", *row))
        view = add("bufferViews", dict(buffer=0, byteOffset=offset,
                   byteLength=len(binary) - offset, target=34963 if index else 34962))
        spec = dict(bufferView=view, componentType=5123 if index else 5126,
                    count=len(rows), type="SCALAR" if index else "VEC3")
        if kind == "POSITION":
            spec.update(min=list(map(min, zip(*rows))), max=list(map(max, zip(*rows))))
        return add("accessors", spec)

    for line in lines:
        name = line.strip().removeprefix("Robert ")
        fields = next(lines).split()
        parent, count = int(fields[0]), int(fields[-1])
        node = dict(name=name, translation=list(map(float, fields[1:4])),
                    rotation=list(map(float, fields[4:8])))
        node_id = add("nodes", node)
        if name == "Muzzle":
            node["scale"] = [0, 0, 0]
        if parent >= 0:
            doc["nodes"][parent].setdefault("children", []).append(node_id)
        if not count:
            continue

        # Preserve split normals at ridges and material boundaries.
        vertices, indices = {}, []
        for _ in range(count * 3):
            v = struct.unpack("<6f", struct.pack("<6f", *map(float, next(lines).split())))
            if not all(map(math.isfinite, v)) or abs(math.hypot(*v[3:]) - 1) > 1e-4:
                raise ValueError(f"Invalid vertex in {name}")
            indices.append((vertices.setdefault(v, len(vertices)),))
        attrs = dict(POSITION=accessor([v[:3] for v in vertices], "POSITION"),
                     NORMAL=accessor([v[3:] for v in vertices], "NORMAL"))
        coat = material(map(float, fields[8:11]), fields[11])
        if coat not in doc["materials"]:
            add("materials", coat)
        primitive = dict(attributes=attrs, indices=accessor(indices, "indices"),
                         material=doc["materials"].index(coat))
        node["mesh"] = add("meshes", dict(name=name, primitives=[primitive]))

    if motion is not None:
        animation_tracks(motion, doc, binary, add)
    doc["buffers"] = [dict(byteLength=len(binary))]
    header = json.dumps(doc, separators=(",", ":"), allow_nan=False).encode()
    header += b" " * (-len(header) % 4)
    binary.extend(bytes(-len(binary) % 4))
    size = 28 + len(header) + len(binary)
    return (struct.pack("<4sIII4s", b"glTF", 2, size, len(header), b"JSON") + header
            + struct.pack("<I4s", len(binary), b"BIN\0") + binary)


def check_materials(blob):
    """Inspect actual serialized primitives so enum or mesh routing errors fail CI."""
    length = struct.unpack_from("<I", blob, 12)[0]
    doc = json.loads(blob[20:20 + length])
    coats = {m["name"]: doc["materials"][m["primitives"][0]["material"]]
             for m in doc["meshes"]}
    for part, expected in {"Helmet": "paint", "Rear beacon": "sensor",
                           "Face Frame": "rubber", "Hip housing": "frame",
                           "Belt lock": "metal"}.items():
        if coats[part]["name"] != expected:
            raise ValueError(f"{part} should use {expected}")
    sensors = {"Rear beacon", "Left Sensor glint", "Right Sensor glint"}
    if "Muzzle" in coats:
        sensors.add("Muzzle")
    for name, coat in coats.items():
        emits = any(coat.get("emissiveFactor", []))
        if emits != (name in sensors) or emits != (coat["name"] == "sensor"):
            raise ValueError(f"Unexpected emission for {name}")
    metal = coats["Belt lock"]["pbrMetallicRoughness"]
    frame = coats["Hip housing"]["pbrMetallicRoughness"]
    if metal["metallicFactor"] <= frame["metallicFactor"]:
        raise ValueError("Metal should be more metallic than the frame")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("--kit", action="store_true", help="Sample motion using Model 07 collision geometry")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--last-stand", action="store_true", help="Export the independent head-loss scene")
    modes.add_argument("--motion", action="store_true", help="Include the four gait and four failure clips")
    destination = parser.add_mutually_exclusive_group(required=True)
    destination.add_argument("--check", action="store_true")
    destination.add_argument("--output", type=Path)
    args = parser.parse_args()
    command = [str(args.executable.resolve())]
    data = subprocess.check_output(command + (["--last-stand"] if args.last_stand else []), text=True)
    motion = None
    if args.motion or args.last_stand:
        clip = "--last-stand-clip" if args.last_stand else "--clips"
        motion = subprocess.check_output(command + [clip] + (["--kit"] if args.kit else []),
                                         text=True).splitlines()
    glb = convert(iter(data.splitlines()), motion)
    if args.check:
        check_materials(glb)
        if args.motion or args.last_stand:
            size = struct.unpack_from("<I", glb, 12)[0]
            doc = json.loads(glb[20:20+size])
            names = ["LastStand"] if args.last_stand else [
                    "Sprint", "Pivot", "SoftGround", "ReducedPower",
                    "Trip", "SectionLoss", "LineBreak", "Washout"]
            if [c["name"] for c in doc["animations"]] != names:
                raise ValueError("Missing motion clips")
            for clip in doc["animations"]:
                targets = {(doc["nodes"][c["target"]["node"]]["name"], c["target"]["path"])
                           for c in clip["channels"]}
                required = {("Pack mount", "rotation"), ("Left Hip Joint", "rotation"),
                            ("Lower Torso", "translation"), ("Pelvis", "translation")}
                if args.last_stand:
                    required.update({("Muzzle", "scale"), ("Head", "translation"), ("Head", "rotation"),
                                     ("Right Shoulder Joint", "rotation"), ("Projector", "rotation")})
                if clip["name"] == "SectionLoss":
                    required.add(("Left Knee linkage", "translation"))
                if clip["name"] == "Pivot":
                    required.add(("Left Toe axis", "rotation"))
                if clip["name"] in {"Trip", "SectionLoss", "Washout"}:
                    required.add(("Lower Torso", "rotation"))
                if not required <= targets:
                    raise ValueError("Missing motion channels")
    else:
        with args.output.open("xb") as out:
            out.write(glb)
