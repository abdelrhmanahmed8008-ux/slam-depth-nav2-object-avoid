#!/usr/bin/env python3
import sys
import os
from PIL import Image
import numpy as np
import yaml

map_yaml = sys.argv[1] if len(sys.argv) > 1 else \
    os.path.expanduser('~/gigabot_maps/gigabot_map.yaml')

if not os.path.exists(map_yaml):
    print(f"Error: Map file not found at {map_yaml}")
    sys.exit(1)

with open(map_yaml) as f:
    m = yaml.safe_load(f)

pgm_path = os.path.join(os.path.dirname(map_yaml), m['image'])
if not os.path.exists(pgm_path):
    # Try replacing .yaml with .pgm if not found
    pgm_path = map_yaml.replace('.yaml', '.pgm')

if not os.path.exists(pgm_path):
    print(f"Error: Image file not found at {pgm_path}")
    sys.exit(1)

img = np.array(Image.open(pgm_path))
h, w = img.shape
free = (img > 250).sum() / img.size * 100
wall = (img < 50).sum() / img.size * 100
unknown = 100 - free - wall

print(f"Map size:     {w} x {h} pixels")
print(f"Resolution:   {m['resolution']}m/pixel")
print(f"Real size:    {w * m['resolution']:.1f}m x {h * m['resolution']:.1f}m")
print(f"Free space:   {free:.1f}%")
print(f"Walls:        {wall:.1f}%")
print(f"Unknown:      {unknown:.1f}%")
print(f"Origin:       {m['origin']}")

if wall < 0.5:
    print("WARNING: Very few wall pixels — map may be empty or SLAM not working")
elif free < 1.0:
    print("WARNING: Very little free space — map may not have built correctly")
else:
    print("Map quality: OK")
