# Car design

The car drives all four wheels and turns like a tank: the left and right sides run at different speeds. It can turn on the spot in a dead-end tunnel and has no steering parts.

All pictures are 3D renders of **version 3**, the last finished design. There are no pictures of version 4 yet.

## Version 3

| Front | Rear |
|---|---|
| ![Front](../images/v3_01_front.png) | ![Rear](../images/v3_06_rear.png) |

| Item | Value |
|---|---|
| Length × width × height | 350 × 314 × 275 mm |
| Wheels | 4 × Ø130 × 60 mm, 220 mm wheelbase |
| Ground clearance | 42 mm |
| Weight | about 4.4 kg, estimated |
| Motors | 4 × 12 V gear motor, 37 mm, about 107 rpm, with encoder |
| Motor torque needed | at least 5 kg·cm in continuous use, estimated |
| Top speed | about 0.7 m/s, estimated |
| Battery | 11.1 V, 5.2 Ah lithium-ion pack with protection board |
| Running time | about 1.5 hours, estimated at 30 W average |

- The LiDAR is on top, above the phone, so nothing on the car blocks its 360° view.
- The phone holder tilts and adjusts to phones 140 to 172 mm long, 64 to 82 mm wide and up to 12 mm thick, case included.
- The two sensors sit in an open tower, where tunnel air reaches them.
- The battery is low and central. The centre of gravity is about 97 mm above the ground.
- The body prints in two halves of 180 × 150 × 90 mm. The top deck is a 3 mm aluminium sheet.

![Main dimensions](../images/v3_05_dimensions.png)
![Main parts](../images/v3_02_main_parts.png)
![Inside, upper level](../images/v3_03_inside_upper.png)
![Inside, lower level](../images/v3_04_inside_lower.png)
![Phone holder with three phone sizes](../images/v3_08_phone_sizes.png)

With the MK4 scan head in place of the D500:

![MK4 head on the tower](../images/v3_07_with_MK4_head.png)

## Version 4, unfinished draft

Version 4 is a lighter car for a budget of 15,000 rupees.

- One-piece body with 2 mm walls, 3 mm at the rear motors.
- Deck, tray, tower plate, sensor carrier, D500 adapter and bumper cut from 3 mm sheet.
- 100 × 44 mm wheels directly on the 6 mm motor shafts.
- Four 60 rpm Rhino GB37 motors, with encoders on the front two only.
- LED strip instead of two lamps.

What still blocks it:

- **Front motor (RMCS-4096).** No drawing was found. Its screw holes, boss and length in the model are a guess.
- **Battery.** The seller does not state the maximum current. It must be 10 A or more.
- **Pictures.** None were made, so nobody has looked at the model for visible mistakes.

## Checks

These checks look at shapes in the 3D model only. They do not check strength, and they are not tests of a real car.

| Check in the 3D model | Version 3 | Version 4 draft |
|---|---|---|
| Unplanned overlaps between parts | None found | None found, but the front motor shape is a guess |
| LiDAR view blocked by the car | None | None |
| Phone camera view, 80° × 54° | Clear | Clear |
| Small, medium and large phone, tilted 20° forward to 25° back | No contact, cable not included | No contact |
| MK4 head on the tower | Fits facing forward | No overlap |
| Printed and sheet parts | 17, each one closed solid | 15, each one closed solid |

## Measure before making any part

- The motors, battery, converter, motor drivers and sensor boards that are actually bought. Several sizes in the model are typical values.
- The D500 against its adapter plate.
- The camera position of the phone. The lens in the model is only an example.
- The wheel fit on the 6 mm motor shaft.
- Dust sealing. The body has open vents, so it needs foam filters.
