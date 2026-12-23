# Version 3

The last finished design. It was checked in the 3D model only and has never been built.

| File | What it is |
|---|---|
| MINEVX_rover_v3.blend | The model, for Blender 5.3 |
| build.py | Script that makes the model |
| check.py | Script that checks overlaps, LiDAR and camera view, phone tilt and weight |
| check-results | Results for a small, medium and large phone |

The version 3 print files are left out on purpose. They were replaced and should not be ordered.

Units are mm. Front is -Y and up is +Z. Use full paths:

```
blender --background --factory-startup --python build.py -- OUT_DIR [MK4_Lite_Working_Model.blend]
blender --background --factory-startup --python check.py -- MINEVX_rover_v3.blend result.json
```

The separate MK4 head model that build.py can read is not in this repository. The finished .blend already contains the head.
