"""Convert Husarion's ROSbot 2 meshes into the data header of the ARGoS Qt-OpenGL model.

Usage:
    python3 tools/convert_meshes.py ROSBOT_ROS HUSARION_COMPONENTS_DESCRIPTION OUTPUT

ROSBOT_ROS is a checkout of github.com/husarion/rosbot_ros at tag "humble" (fe7ad11) and
HUSARION_COMPONENTS_DESCRIPTION one of github.com/husarion/husarion_components_description at
branch "ros2" (bfe264c); both are Apache-2.0. OUTPUT is
src/argos3/plugins/robots/rosbot2/simulator/qtopengl_rosbot2_mesh.inc.

Every part is placed as Husarion's URDF places it (rosbot_description/urdf/rosbot/*.xacro and
config/rosbot/basic.yaml), with the RPLIDAR A2 of the ROSbot 2R and the Orbbec Astra camera.
Positions are written in tenths of a millimetre in the robot frame (base_link), and every
triangle is wound counter-clockwise seen from outside, as the meshes' own normals say.
"""
import json
import math
import struct
import sys
import xml.etree.ElementTree as ET

WHEEL_RADIUS = 0.0425  # wheel.urdf.xacro
QUANTUM = 1e-4  # 0.1 mm


# 4x4 matrices as row-major lists of 16 floats ---------------------------------------------------

def mul(a, b):
    return [sum(a[4 * r + k] * b[4 * k + c] for k in range(4)) for r in range(4) for c in range(4)]


def chain(*ms):
    out = ms[0]
    for m in ms[1:]:
        out = mul(out, m)
    return out


def translate(x, y, z):
    return [1, 0, 0, x, 0, 1, 0, y, 0, 0, 1, z, 0, 0, 0, 1]


def scale(s):
    return [s, 0, 0, 0, 0, s, 0, 0, 0, 0, s, 0, 0, 0, 0, 1]


def rpy(roll, pitch, yaw):
    """URDF rotation: Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, 0,
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, 0,
            -sp, cp * sr, cp * cr, 0,
            0, 0, 0, 1]


def apply(m, p, w=1.0):
    return tuple(m[4 * r] * p[0] + m[4 * r + 1] * p[1] + m[4 * r + 2] * p[2] + m[4 * r + 3] * w
                 for r in range(3))


# Triangles: (p0, p1, p2, reference normal), all in the same frame ------------------------------

def transformed(triangles, m):
    return [(apply(m, a), apply(m, b), apply(m, c), apply(m, n, 0.0)) for a, b, c, n in triangles]


def read_stl(path):
    data = open(path, "rb").read()
    (count,) = struct.unpack("<I", data[80:84])
    assert len(data) == 84 + 50 * count, f"{path}: not a binary STL"
    out = []
    for i in range(count):
        v = struct.unpack("<12f", data[84 + 50 * i: 84 + 50 * i + 48])
        out.append((v[3:6], v[6:9], v[9:12], v[0:3]))
    return out


def read_dae(path):
    """Triangles with their effect's diffuse colour, in metres, with the scene's node transforms."""
    root = ET.parse(path).getroot()
    ns = {"c": root.tag.split("}")[0][1:]}
    unit = root.find("c:asset/c:unit", ns)
    assert unit is None or float(unit.get("meter")) == 1.0, f"{path}: unit is not the metre"
    by_id = {e.get("id"): e for e in root.iter() if e.get("id")}

    def floats(source_id):
        source = by_id[source_id.lstrip("#")]
        values = [float(v) for v in source.find("c:float_array", ns).text.split()]
        stride = int(source.find("c:technique_common/c:accessor", ns).get("stride"))
        return [values[i:i + stride] for i in range(0, len(values), stride)]

    def diffuse(material_id):
        effect = by_id[by_id[material_id.lstrip("#")].find("c:instance_effect", ns).get("url").lstrip("#")]
        colour = effect.find(".//c:diffuse/c:color", ns)
        return tuple(float(v) for v in colour.text.split()[:3])

    parts = {}

    def visit(node, m):
        matrix = node.find("c:matrix", ns)
        if matrix is not None:
            m = mul(m, [float(v) for v in matrix.text.split()])  # COLLADA matrices are row-major
        for instance in node.findall("c:instance_geometry", ns):
            bindings = {b.get("symbol"): b.get("target") for b in instance.iter(f"{{{ns['c']}}}instance_material")}
            mesh = by_id[instance.get("url").lstrip("#")].find("c:mesh", ns)
            for tris in mesh.findall("c:triangles", ns):
                inputs = {i.get("semantic"): i for i in tris.findall("c:input", ns)}
                stride = 1 + max(int(i.get("offset")) for i in inputs.values())
                vertices = by_id[inputs["VERTEX"].get("source").lstrip("#")]
                positions = floats(vertices.find("c:input[@semantic='POSITION']", ns).get("source"))
                normals = floats(inputs["NORMAL"].get("source"))
                vo, no = int(inputs["VERTEX"].get("offset")), int(inputs["NORMAL"].get("offset"))
                p = [int(v) for v in tris.find("c:p", ns).text.split()]
                local = []
                for t in range(int(tris.get("count"))):
                    corners = [p[(3 * t + k) * stride:(3 * t + k + 1) * stride] for k in range(3)]
                    n = [sum(normals[c[no]][a] for c in corners) for a in range(3)]
                    local.append((*(positions[c[vo]] for c in corners), n))
                colour = diffuse(bindings[tris.get("material")])
                parts.setdefault(colour, []).extend(transformed(local, m))
        for child in node.findall("c:node", ns):
            visit(child, m)

    for scene in root.iter(f"{{{ns['c']}}}visual_scene"):
        for node in scene.findall("c:node", ns):
            visit(node, scale(1.0))
    return parts


def read_glb(path):
    """Triangles with their material's base colour, in metres, with the scene's node transforms."""
    data = open(path, "rb").read()
    magic, version, _ = struct.unpack("<4sII", data[:12])
    assert magic == b"glTF" and version == 2, f"{path}: not glTF 2 binary"
    (json_length,) = struct.unpack("<I", data[12:16])
    doc = json.loads(data[20:20 + json_length])
    binary = data[20 + json_length + 8:]

    def accessor(index):
        a = doc["accessors"][index]
        view = doc["bufferViews"][a["bufferView"]]
        fmt = {5126: "f", 5125: "I", 5123: "H", 5121: "B"}[a["componentType"]]
        width = {"SCALAR": 1, "VEC3": 3}[a["type"]]
        size = struct.calcsize("<" + fmt)
        stride = view.get("byteStride", size * width)
        start = view.get("byteOffset", 0) + a.get("byteOffset", 0)
        rows = [struct.unpack_from(f"<{width}{fmt}", binary, start + i * stride) for i in range(a["count"])]
        return [r[0] for r in rows] if width == 1 else rows

    def local_matrix(node):
        if "matrix" in node:
            c = node["matrix"]  # glTF matrices are column-major
            return [c[4 * col + row] for row in range(4) for col in range(4)]
        x, y, z, w = node.get("rotation", [0, 0, 0, 1])
        r = [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 0,
             2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 0,
             2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), 0, 0, 0, 0, 1]
        s = node.get("scale", [1, 1, 1])
        return chain(translate(*node.get("translation", [0, 0, 0])), r,
                     [s[0], 0, 0, 0, 0, s[1], 0, 0, 0, 0, s[2], 0, 0, 0, 0, 1])

    parts = {}

    def visit(index, m):
        node = doc["nodes"][index]
        m = mul(m, local_matrix(node))
        if "mesh" in node:
            for primitive in doc["meshes"][node["mesh"]]["primitives"]:
                assert primitive.get("mode", 4) == 4, f"{path}: not triangles"
                positions = accessor(primitive["attributes"]["POSITION"])
                normals = accessor(primitive["attributes"]["NORMAL"])
                indices = accessor(primitive["indices"])
                colour = tuple(doc["materials"][primitive["material"]]["pbrMetallicRoughness"]["baseColorFactor"][:3])
                local = []
                for t in range(0, len(indices), 3):
                    i, j, k = indices[t:t + 3]
                    n = [normals[i][a] + normals[j][a] + normals[k][a] for a in range(3)]
                    local.append((positions[i], positions[j], positions[k], n))
                parts.setdefault(colour, []).extend(transformed(local, m))
        for child in node.get("children", []):
            visit(child, m)

    for index in doc["scenes"][doc.get("scene", 0)]["nodes"]:
        visit(index, scale(1.0))
    return parts


# The robot, as Husarion's URDF assembles it ---------------------------------------------------

def rosbot2_parts(rosbot_ros, components):
    meshes = f"{rosbot_ros}/rosbot_description/meshes/rosbot"
    body_link = translate(0, 0, WHEEL_RADIUS)
    cover_link = chain(body_link, translate(0, 0, 0.0603))
    camera_mount_link = chain(body_link, translate(-0.0141, 0, 0.125))
    lidar_link = chain(cover_link, translate(0.02, 0, 0))  # config/rosbot/basic.yaml
    parts = []

    def add(name, colour, triangles):
        parts.append((name, tuple(colour), triangles))

    add("body", (1.0, 1.0, 1.0), transformed(read_stl(f"{meshes}/body.stl"), chain(
        body_link, translate(0, 0, -0.0173), rpy(math.pi / 2, 0, math.pi / 2), scale(0.001))))
    add("cover", (0.8, 0.0, 0.0), transformed(read_stl(f"{meshes}/cover.stl"), chain(
        cover_link, translate(0, 0, -0.002), rpy(math.pi / 2, 0, math.pi / 2), scale(0.001))))
    wheels = {}
    for x, y, mesh, yaw in [(0.053, 0.096, "wheel_b", math.pi), (0.053, -0.096, "wheel_a", math.pi),
                            (-0.053, 0.096, "wheel_a", 0.0), (-0.053, -0.096, "wheel_b", 0.0)]:
        for colour, triangles in read_dae(f"{meshes}/{mesh}.dae").items():
            wheels.setdefault(colour, []).extend(
                transformed(triangles, chain(body_link, translate(x, y, 0), rpy(0, 0, yaw))))
    for colour, triangles in wheels.items():
        add("wheels", colour, triangles)
    for colour, triangles in read_glb(f"{components}/meshes/rplidar/a2.glb").items():
        add("lidar", colour, transformed(triangles, chain(lidar_link, rpy(math.pi / 2, 0, 0))))
    for colour, triangles in read_glb(f"{components}/meshes/orbbec_astra.glb").items():
        add("camera", colour, transformed(triangles, chain(camera_mount_link, rpy(math.pi / 2, 0, 0))))
    return parts


def cross(u, v):
    return (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])


def sub(u, v):
    return tuple(a - b for a, b in zip(u, v))


def indexed(triangles):
    """Shared quantized positions and counter-clockwise index triples, without degenerate triangles."""
    positions, lookup, out = [], {}, []
    for a, b, c, n in triangles:
        if sum(g * r for g, r in zip(cross(sub(b, a), sub(c, a)), n)) < 0:
            b, c = c, b  # wound against the mesh's normal
        corners = []
        for p in (a, b, c):
            q = tuple(round(v / QUANTUM) for v in p)
            assert all(-32768 <= v <= 32767 for v in q), "position out of int16 range"
            if q not in lookup:
                lookup[q] = len(positions)
                positions.append(q)
            corners.append(lookup[q])
        qa, qb, qc = (positions[i] for i in corners)
        if cross(sub(qb, qa), sub(qc, qa)) != (0, 0, 0):
            out.append(corners)
    assert len(positions) <= 65536, "too many vertices for uint16 indices"
    return positions, out


def numbers(values, indent="      "):
    text, line = [], indent
    for v in values:
        item = f"{v},"
        if len(line) + len(item) > 110:
            text.append(line.rstrip())
            line = indent
        line += item
    text.append(line.rstrip())
    return "\n".join(text)


def main():
    rosbot_ros, components, output = sys.argv[1:4]
    parts = rosbot2_parts(rosbot_ros, components)
    arrays, entries, lo, hi = [], [], [math.inf] * 3, [-math.inf] * 3
    for i, (name, colour, triangles) in enumerate(parts):
        positions, faces = indexed(triangles)
        for p in positions:
            lo, hi = [min(l, v) for l, v in zip(lo, p)], [max(h, v) for h, v in zip(hi, p)]
        arrays.append(f"   static const std::int16_t ROSBOT2_MESH_POSITIONS_{i}[] = {{\n"
                      f"{numbers(v for p in positions for v in p)}\n   }};\n"
                      f"   static const std::uint16_t ROSBOT2_MESH_TRIANGLES_{i}[] = {{\n"
                      f"{numbers(v for f in faces for v in f)}\n   }};\n")
        rgb = ", ".join(f"{v:.3f}f" for v in colour)
        entries.append(f'      {{ "{name}", {{ {rgb} }}, ROSBOT2_MESH_POSITIONS_{i}, '
                       f"ROSBOT2_MESH_TRIANGLES_{i}, {len(faces)} }},")
        print(f"{name:7s} {len(positions):6d} vertices {len(faces):6d} triangles  colour {rgb}")
    print("bounding box (m):", [round(v * QUANTUM, 4) for v in lo], "..", [round(v * QUANTUM, 4) for v in hi])
    with open(output, "w", newline="\n") as f:
        f.write(f"""/**
 * @file <argos3/plugins/robots/rosbot2/simulator/qtopengl_rosbot2_mesh.inc>
 *
 * Generated by tools/convert_meshes.py; do not edit.
 *
 * Converted from Husarion's meshes of the ROSbot 2 (github.com/husarion/rosbot_ros, tag humble,
 * fe7ad11), the RPLIDAR A2 and the Orbbec Astra (github.com/husarion/husarion_components_description,
 * branch ros2, bfe264c), licensed under the Apache License 2.0 (LICENSES/Apache-2.0.txt). Changes:
 * placed in the robot frame as Husarion's URDF places them, positions rounded to 0.1 mm.
 */

namespace argos {{

{chr(10).join(arrays)}
   static const SROSbot2MeshPart ROSBOT2_MESH_PARTS[] = {{
{chr(10).join(entries)}
   }};

}}
""")


if __name__ == "__main__":
    main()
