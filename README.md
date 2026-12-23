<div align="center">

# MINEVX

**A tunnel inspection rover that goes in before people do**

![Status: design stage](https://img.shields.io/badge/status-design_stage-orange)
![Version 3: finished design](https://img.shields.io/badge/v3-finished_design-0a7f86)
![Version 4: draft](https://img.shields.io/badge/v4-unfinished_draft-lightgrey)
![Made with Blender 5.3](https://img.shields.io/badge/Blender-5.3-e87d0d?logo=blender&logoColor=white)

[Project idea](docs/project-idea.md) · [Car design](docs/car-design.md) · [Wiring](docs/wiring.md) · [Parts and cost](docs/parts-and-cost.md) · [Build plan](docs/build-and-test-plan.md)

<img src="images/v3_01_front.png" alt="MINEVX rover, version 3, 3D render" width="800">

</div>

MINEVX is a small four-wheel rover that maps a tunnel with LiDAR and marks methane, temperature and humidity readings on that map, so a laptop can show where the hazards are.

> **Status, 23 December 2026: a design on paper.** Nothing has been built, printed or tested yet. The picture above is a 3D render, not a photo.

> **Safety:** the rover is not certified for explosive gas. Test it only in a corridor, a mock tunnel or an area declared gas-free. Never use it to decide that air is safe to breathe.

## The idea

Many student rovers only stream video or show a gas number. MINEVX is planned around four features:

1. **Hazard map.** Every methane, temperature and humidity reading is saved with its position on the LiDAR map.
2. **Safe return.** The rover turns back by itself when methane rises, the battery gets low or the laptop link drops.
3. **Phone as vision computer.** An app on the phone detects objects and sends the phone's motion readings, which leaves the Raspberry Pi free for mapping and driving.
4. **Swappable scan head.** The D500 LiDAR maps while driving. The MK4 head bolts to the same four holes for detailed roof scans while the rover stands still.

[Read the full project idea](docs/project-idea.md)

## How it works

```mermaid
flowchart LR
  L[D500 LiDAR] --> P[Raspberry Pi 4<br/>mapping and driving]
  A[Phone<br/>object detection] --> P
  S[MQ-4 and BME280<br/>gas, temperature, humidity] --> E[ESP32<br/>motors and sensors]
  E <--> P
  E --> M[4-wheel drive]
  P <-->|Wi-Fi| C[Laptop<br/>hazard map]
```

This is the planned system. See [the wiring](docs/wiring.md) for the details.

## The car

| Rear view | Inside |
|---|---|
| ![Rear view of version 3](images/v3_06_rear.png) | ![Inside version 3, lower level](images/v3_04_inside_lower.png) |

![Main parts of version 3](images/v3_02_main_parts.png)

| | Version 3 | Version 4 |
|---|---|---|
| State | Last finished design, checked in the 3D model | Lighter draft, **not finished** |
| Size (L × W × H) | 350 × 314 × 275 mm | 320 × 276 × 264 mm |
| Wheels | 130 × 60 mm | 100 × 44 mm |
| Ground clearance | 42 mm | about 27 mm |
| Estimated weight | 4.4 kg | 3.1 kg |
| Estimated top speed | about 0.7 m/s | about 0.3 m/s |
| Body | two printed halves, 4 mm walls | one print, 2 mm walls |

Version 4 is waiting for two facts: a drawing of the front motor and the maximum current of the battery. **Do not order parts or prints from either version yet.**

[Read the car design, with more pictures](docs/car-design.md)

## What is in this repository

| Folder or file | Contents |
|---|---|
| [docs/project-idea.md](docs/project-idea.md) | The idea, the sensors, alarm actions and limits |
| [docs/car-design.md](docs/car-design.md) | Pictures, dimensions, 3D model checks and open points |
| [docs/wiring.md](docs/wiring.md) | How the electronics connect |
| [docs/parts-and-cost.md](docs/parts-and-cost.md) | Version 4 parts list with prices |
| [docs/build-and-test-plan.md](docs/build-and-test-plan.md) | What to do next, in order |
| [design/v3](design/v3) | Version 3 Blender model, scripts and check results |
| [design/v4-draft](design/v4-draft) | Version 4 draft model, scripts, templates and check results |
| [images](images) | Renders of version 3 |

The phone app and the rover software are not in this repository.
