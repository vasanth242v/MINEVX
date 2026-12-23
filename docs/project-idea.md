# Project idea

The rover goes into a tunnel before people do and brings back one map that shows where the hazards are.

1. **Hazard map.** Every methane, temperature and humidity reading is saved with its position on the LiDAR map, so the laptop shows where the gas is and how it spreads.
2. **Safe return.** The rover turns back by itself when methane rises, the battery gets low or the laptop link drops. It retraces the path it already mapped.
3. **Phone as vision computer.** The MINEVEX app detects objects on the phone and sends the phone's motion readings, so the Raspberry Pi is free for mapping and driving.
4. **Swappable scan head.** The D500 maps while driving. The MK4 head bolts to the same four holes, for detailed scans of the roof while the rover stands still.

These are planned features. None has been built or tested yet.

## Sensors

Only two sensors are added to the car: MQ-4 and BME280. The LiDAR, the phone and the motors supply the rest.

| Sensor | What it gives | Part | Position on the car |
|---|---|---|---|
| Methane | Shows that gas is present and rising | MQ-4 module | Open tower, under the LiDAR |
| Temperature, humidity | Heat stress, and air pressure too | BME280 | Open tower, away from the MQ-4, which runs hot |
| Camera, motion | Objects, turning and tilt | Phone | Front holder |
| 360° distance | Map and obstacles at LiDAR height | LDROBOT D500 | Top of the tower |
| Wheel encoders | Speed and distance | Built into gear motors: all four in version 3, the front two in version 4 | Inside the body |

## Planned alarm actions

| Reading | Rover action |
|---|---|
| Methane signal clearly above its clean-air level | Warn on the laptop |
| Methane signal far above its clean-air level | Stop and return |
| Temperature above the chosen limit | Warn on the laptop |
| Phone, Raspberry Pi or a sensor stops sending | Stop the motors |

The two methane steps must be chosen in a test, after warming up the MQ-4 and recording its clean-air level.

## Limits

- **Not certified for explosive gas.** Test only in a building corridor, a mock tunnel or an area declared gas-free, and never in a gassy underground mine. Equipment for gassy mines needs approved flameproof or intrinsically safe construction.
- **The MQ-4 cannot give a reliable methane percentage.** It also reacts to humidity and other gases.
- **Carbon monoxide and oxygen are not measured.** Never use this rover to decide that air is safe to breathe.
- **Blind spot.** The LiDAR scans more than 20 cm above the ground. It does not see lower rocks or holes in the floor.

## Sources

- [D500 / STL-19P LiDAR datasheet](https://files.waveshare.com/wiki/D500-LiDAR-Kit/LDROBOT_STL-19P_Datasheet_EN_v1.0%281%29.pdf)
- [D500 kit page](https://www.waveshare.com/wiki/D500_LiDAR_Kit)
- [MQ-4 module](https://protosupplies.com/product/natural-gas-methane-sensor-module/)
