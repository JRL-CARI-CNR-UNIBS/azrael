# Maps

| Map | Default | Frame | Notes |
|---|---|---|---|
| `sar_map` | yes (all launch files) | same frame as `cari_map_pianta` | 2026-12-16 (named `nuova_mappa2_pianta_globale` until 2026-12-18), aligned with align_map.py; same walls as `cari_map_pianta` (median distance 0) on a larger sheet (34 x 40 m, origin -9.50, -9.03) |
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

## Zones

Named areas of a map, for any node that needs them (the slip survey uses them to restrict the
coverage: `slip_survey.launch.yml zones:=<name or tag>`). They are in `<map>_zones.yaml` next to the
map yaml, for example `sar_map_zones.yaml`, and are drawn with
`../tools/zone_editor.html`: open it in a browser, drag in the map yaml and pgm (and the zones file,
if there is one), draw, then **Salva yaml** and copy the file here.

```yaml
map: sar_map.yaml   # map the zones were drawn on
frame_id: map                           # coordinates in the frame of the map [m]
zones:
  - name: corridoio                     # unique
    tags: [survey, slow]                # free labels: a node selects zones by name or by tag
    note: "optional text"
    polygon: [[4.0, 1.2], [15.5, 1.2], [15.5, 3.4], [4.0, 3.4]]   # >= 3 vertices, not closed
```

- Polygons are simple (not self-intersecting); a point is inside by the even-odd rule.
- A selector is a comma separated list of names and tags: a zone is selected if its name or one of
  its tags is in the list. A name or tag that matches nothing is an error, not an empty selection.
- Tags in `sar_map_zones.yaml`: `cari` (CARI lab: `FreeArea`, `CariLab`), `sar` (`MMT`). Document here a tag
  when a node starts giving it a meaning.
- Reader: `load_zones`, `select_zones`, `zones_mask` in `azrael_openloop_test/coverage.py`.
- If the map is realigned (`align_map.py`), the zones must be moved with it.
