# Maps

| Map | Default | Frame | Notes |
|---|---|---|---|
| `nuova_mappa2_pianta_globale` | yes (all launch files) | same frame as `cari_map_pianta` | 2026-12-16, aligned with align_map.py; same walls as `cari_map_pianta` (median distance 0) on a larger sheet (34 x 40 m, origin -9.50, -9.03) |
| `cari_map_pianta` | no | floor plan of the SAR lab: origin at the inner south-west corner of the white area, x along the long side towards door -1.C, y towards the vision area | slam_toolbox, 2026-12-16, second round with loop closure; rigid fit on all the walls and pillars of the floor plan (cabinets excluded); isolated obstacles removed |
| `cari_map_aligned` | no | about 2 deg and a few decimetres from `cari_map_pianta` | previous map, 2026-12-15 |
| `cari_map` | no | SLAM frame | original map |

Not in the floor plan: the row of cabinets between the control area and the vision area (south face at y about 5.8-6.3)
and the cabinets on the -y side of the control area (about 0.7 m deep). Residual: the x and y walls of the map are 2-3 deg
from perpendicular; median distance of the walls from the floor plan 8 cm.

AMCL has no fixed initial pose (`set_initial_pose: false` in `config/nav_params.yaml`): give it with 2D Pose Estimate in
RViz, Fixed Frame `map`.

To bring a new SLAM map into this frame:

```bash
ros2 run azrael_app align_map.py new_map.yaml --ref $(ros2 pkg prefix azrael_app)/share/azrael_app/map/cari_map_pianta.yaml
```
