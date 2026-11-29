from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

from scipy.ndimage import gaussian_filter
from scipy.spatial import ConvexHull
from scipy.interpolate import LinearNDInterpolator
from PIL import Image

ROOT = Path.home() / "lunar_nav_ws"
TERRAIN = ROOT / "terrain"
WORLD = ROOT / "worlds"

SEED = 42
SMALL_ROCKS = 100
LARGE_ROCKS = 20
TEXTURE_SIZE = 2048

rng = np.random.default_rng(SEED)

# Read existing terrain geometry
source = TERRAIN / "lunar_terrain.obj"
lines = source.read_text().splitlines()

vertices = np.array([
    list(map(float, line.split()[1:4]))
    for line in lines
    if line.startswith("v ")
])

xmin, ymin, zmin = vertices.min(axis=0)
xmax, ymax, zmax = vertices.max(axis=0)

print("Terrain bounds:")
print("X:", xmin, xmax)
print("Y:", ymin, ymax)
print("Z:", zmin, zmax)

height = LinearNDInterpolator(
    vertices[:, :2], vertices[:, 2]
)

# Generate multiscale regolith texture
print("Generating regolith texture...")

texture = np.zeros((TEXTURE_SIZE, TEXTURE_SIZE))

for scale, strength in [
    (0.5, 7),
    (2, 12),
    (8, 15),
    (30, 12),
    (80, 8)
]:
    noise = rng.normal(size=texture.shape)
    noise = gaussian_filter(noise, scale)
    noise /= max(noise.std(), 1e-8)
    texture += strength * noise

texture = np.clip(125 + texture, 45, 200)

rgb = np.stack([
    texture * 1.02,
    texture,
    texture * 0.96
], axis=-1)

rgb = np.clip(rgb, 0, 255).astype(np.uint8)

texture_path = TERRAIN / "regolith.png"
Image.fromarray(rgb).save(texture_path)

# Add planar texture coordinates to terrain
print("Adding terrain texture coordinates...")

output = []

for line in lines:
    if line.startswith(("vt ", "mtllib ", "usemtl ")):
        continue
    if not line.startswith("f "):
        output.append(line)

for x, y, z in vertices:
    u = (x - xmin) / (xmax - xmin)
    v = (y - ymin) / (ymax - ymin)
    output.append(f"vt {u} {v}")

for line in lines:
    if line.startswith("f "):
        face = []

        for token in line.split()[1:]:
            parts = token.split("/")
            vi = int(parts[0])

            if vi < 0:
                vi = len(vertices) + vi + 1

            if len(parts) == 3 and parts[2]:
                face.append(f"{vi}/{vi}/{parts[2]}")
            else:
                face.append(f"{vi}/{vi}")

        output.append("f " + " ".join(face))

textured_mesh = TERRAIN / "lunar_terrain_textured.obj"
textured_mesh.write_text("\n".join(output) + "\n")

# Load existing lunar world
tree = ET.parse(WORLD / "lunar.sdf")
world = tree.getroot().find("world")

visual = world.find(
    "model[@name='lunar_terrain']/link/visual"
)

visual.find("geometry/mesh/uri").text = (
    textured_mesh.as_uri()
)

material = visual.find("material")
if material is not None:
    visual.remove(material)

material = ET.SubElement(visual, "material")
ET.SubElement(material, "diffuse").text = "1 1 1 1"

pbr = ET.SubElement(material, "pbr")
metal = ET.SubElement(pbr, "metal")

ET.SubElement(metal, "albedo_map").text = str(texture_path)
ET.SubElement(metal, "roughness").text = "0.95"
ET.SubElement(metal, "metalness").text = "0.0"

# Generate reusable irregular rock meshes
print("Generating rock meshes...")

rock_dir = TERRAIN / "rocks"
rock_dir.mkdir(exist_ok=True)

rock_meshes = []

for i in range(8):
    points = rng.normal(size=(35, 3))
    points /= np.linalg.norm(points, axis=1)[:, None]
    points *= rng.uniform(0.65, 1.0, (35, 1))

    hull = ConvexHull(points)

    path = rock_dir / f"rock_{i}.obj"

    with path.open("w") as f:
        for p in points:
            f.write(f"v {p[0]} {p[1]} {p[2]}\n")

        for face, equation in zip(
            hull.simplices, hull.equations
        ):
            a, b, c = points[face]
            if np.dot(
                np.cross(b-a, c-a), equation[:3]
            ) < 0:
                face = face[[0, 2, 1]]

            f.write(
                "f " + " ".join(
                    str(j+1) for j in face
                ) + "\n"
            )

    rock_meshes.append(path)

# Scatter rocks across the terrain
print("Placing rocks...")

rock_count = 0

for count, size_range in [
    (SMALL_ROCKS, (0.025, 0.12)),
    (LARGE_ROCKS, (0.20, 0.65))
]:
    placed = 0

    for _ in range(count * 30):
        if placed >= count:
            break

        x = rng.uniform(xmin + 1, xmax - 1)
        y = rng.uniform(ymin + 1, ymax - 1)

        # Preserve a clear initial spawn area
        if np.hypot(x, y) < 1.5:
            continue

        z = float(height(x, y))

        if not np.isfinite(z):
            continue

        size = rng.uniform(*size_range)
        mesh = rock_meshes[
            rng.integers(len(rock_meshes))
        ]

        model = ET.SubElement(
            world, "model",
            {"name": f"lunar_rock_{rock_count}"}
        )

        ET.SubElement(model, "static").text = "true"

        yaw = rng.uniform(0, 2*np.pi)

        ET.SubElement(model, "pose").text = (
            f"{x} {y} {z} 0 0 {yaw}"
        )

        link = ET.SubElement(
            model, "link", {"name": "rock"}
        )

        for kind in ["collision", "visual"]:
            element = ET.SubElement(
                link, kind, {"name": kind}
            )

            geometry = ET.SubElement(
                element, "geometry"
            )

            mesh_element = ET.SubElement(
                geometry, "mesh"
            )

            ET.SubElement(mesh_element, "uri").text = (
                mesh.as_uri()
            )

            ET.SubElement(mesh_element, "scale").text = (
                f"{size} {size*0.8} {size*0.7}"
            )

        mat = ET.SubElement(element, "material")
        shade = rng.uniform(0.22, 0.48)

        ET.SubElement(mat, "diffuse").text = (
            f"{shade} {shade} {shade*0.95} 1"
        )

        rock_count += 1
        placed += 1

# Save separate experimental world
ET.indent(tree, space="  ")

destination = WORLD / "lunar_experiment.sdf"
tree.write(destination, encoding="unicode")

print("Rocks placed:", rock_count)
print("World saved:", destination)
print("Environment generation complete.")
