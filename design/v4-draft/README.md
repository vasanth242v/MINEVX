# Version 4: unfinished draft

**Do not order prints or cut sheets from these files.** The front motors (RMCS-4096) have no drawing, so their holes, boss and length in the model are a guess.

| File or folder | What it is |
|---|---|
| MINEVX_rover_v4_UNFINISHED_DRAFT.blend | The model, for Blender 5.3 |
| NOT-READY-TO-PRINT | Joined STL with 9 parts. Only to look at |
| sheet-templates | Draft DXF and A3 PDF for the 3 mm sheet parts |
| check-results | Results for a small, medium and large phone |
| build.py, check.py | Make and check the model |
| join_print.py, sheet.py | Make the joined STL and the sheet templates |
| render.py, label.py, render/ | Picture scripts, edited for version 4 but never run |

Units are mm. Front is -Y and up is +Z. Use full paths:

```
blender --background --factory-startup --python build.py -- OUT_DIR MK4_Lite_Working_Model.blend
blender --background --factory-startup --python check.py -- FILE.blend OUT.json LENGTH HEIGHT THICKNESS
blender --background --factory-startup --python join_print.py -- ROVER.blend OUT_DIR
blender --background --factory-startup --python sheet.py -- ROVER.blend OUT_DIR
```

The separate MK4 head model that build.py reads is not in this repository. The .blend already contains the head.

## State on 23 December 2026

- Size 320 × 276 × 264 mm. Ground clearance 27 mm. Estimated weight 3.06 kg with plywood sheet.
- The checks found no unplanned overlaps for three phone sizes, and clear LiDAR and camera views.
- The rear motor follows the RMCS-4086 drawing. Its screws may go at most 3.5 mm into the gearbox.
- The front motor is assumed to match the rear one, with a 70 mm body. It sits on a small removable plate on each side, so a different hole pattern should change only those plates.
- With the front motor assumed here, its shaft reaches 12.3 mm into the wheel hub. It could be only 6 mm.
- Strength is not checked. Nothing has been printed or tested.
