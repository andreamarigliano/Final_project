#!/usr/bin/env python3
"""Update the occupancy map from the scene's static box obstacles."""

from pathlib import Path
import math
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import yaml


def pose(element):
    values = [
        float(value)
        for value in element.findtext(
            "pose", default="0 0 0 0 0 0"
        ).split()
    ]
    if len(values) != 6 or any(abs(v) > 1e-9 for v in values[3:]):
        raise RuntimeError("This map generator expects unrotated obstacles.")
    return np.array(values[:3])


workspace = Path.cwd()
world_file = (
    workspace / "src/sample_library_description/worlds/sample_library.sdf"
)
map_file = (
    workspace / "src/sample_library_bringup/maps/sample_library.yaml"
)

metadata = yaml.safe_load(map_file.read_text())
image_path = Path(metadata["image"])
if not image_path.is_absolute():
    image_path = map_file.parent / image_path

original = cv2.imread(str(image_path), cv2.IMREAD_GRAYSCALE)
if original is None:
    raise RuntimeError(f"Cannot read {image_path}")

resolution = float(metadata["resolution"])
origin = metadata["origin"]
if abs(float(origin[2])) > 1e-9 or metadata.get("negate", 0) != 0:
    raise RuntimeError("Expected an unrotated map with negate: 0.")

height, width = original.shape
image = np.full((height, width), 254, dtype=np.uint8)

world = ET.parse(world_file).getroot().find("world")
scan_height = 0.26
obstacles = []

for model in world.findall("model"):
    if model.get("name") == "floor":
        continue
    if model.findtext("static", default="false").strip() not in ("true", "1"):
        continue

    if not model.findall("link/collision"):
        continue

    model_position = pose(model)

    for link in model.findall("link"):
        link_position = model_position + pose(link)

        for collision in link.findall("collision"):
            size_element = collision.find("geometry/box/size")
            if size_element is None:
                raise RuntimeError("Static obstacle is not a box.")

            size = np.array([float(v) for v in size_element.text.split()])
            center = link_position + pose(collision)
            lower, upper = center - size / 2, center + size / 2

            if not lower[2] <= scan_height <= upper[2]:
                continue

            x0 = math.floor((lower[0] - origin[0]) / resolution + 1e-9)
            x1 = math.ceil((upper[0] - origin[0]) / resolution - 1e-9)
            y0 = math.floor((lower[1] - origin[1]) / resolution + 1e-9)
            y1 = math.ceil((upper[1] - origin[1]) / resolution - 1e-9)

            x0, x1 = max(0, x0), min(width, x1)
            y0, y1 = max(0, y0), min(height, y1)

            image[height-y1:height-y0, x0:x1] = 0
            obstacles.append(model.get("name"))

if not {"workbench", "ur5e_pedestal"}.issubset(set(obstacles)):
    raise RuntimeError("Workbench or pedestal missing: map not saved.")

if not cv2.imwrite(str(image_path), image):
    raise RuntimeError("Map write failed.")

print("Map updated:", image_path)
print("Obstacles:", ", ".join(sorted(set(obstacles))))
print("Occupied cells:", int(np.count_nonzero(image == 0)))
