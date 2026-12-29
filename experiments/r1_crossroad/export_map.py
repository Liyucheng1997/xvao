"""Export the live map's OpenDRIVE, environment-object boxes and spawn points (read-only, no ticks)."""
import json
import sys
from collections import Counter
from pathlib import Path

import carla

out = Path(sys.argv[1] if len(sys.argv) > 1 else "experiments/r1_crossroad/map_cache")
out.mkdir(parents=True, exist_ok=True)
c = carla.Client("127.0.0.1", 2000)
c.set_timeout(60)
w = c.get_world()
m = w.get_map()
name = m.name.split("/")[-1]
print("map", name)
(out / f"{name}.xodr").write_text(m.to_opendrive())
objs = []
for lab in ["Buildings", "Walls", "Fences", "Vegetation", "Poles", "Static", "GuardRail", "Bridge", "Other"]:
    L = getattr(carla.CityObjectLabel, lab, None)
    if L is None:
        continue
    for o in w.get_environment_objects(L):
        bb = o.bounding_box
        objs.append(dict(label=lab, id=o.id, name=o.name, cx=bb.location.x, cy=bb.location.y, cz=bb.location.z,
                         ex=bb.extent.x, ey=bb.extent.y, ez=bb.extent.z, yaw=bb.rotation.yaw))
(out / "env_objects.json").write_text(json.dumps(objs))
sps = [dict(x=s.location.x, y=s.location.y, z=s.location.z, yaw=s.rotation.yaw) for s in m.get_spawn_points()]
(out / "spawn_points.json").write_text(json.dumps(sps))
print(Counter(o["label"] for o in objs), "spawn points", len(sps))
