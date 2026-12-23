# Build and test plan

Nothing in this plan has been done yet.

## Before buying or printing

- [ ] Get the drawing of the encoder motor (RMCS-4096) from Robokits.
- [ ] Ask Battery Works for the maximum current of the battery. It must be 10 A or more.
- [ ] Correct the version 4 model, then make pictures and look for mistakes.

## Build and test

1. Buy the motors, wheels, drivers and battery. Measure them and correct the model.
2. Print the body, fit the drive and test it by remote control with the emergency stop.
3. Add the Raspberry Pi and D500. Make a map of a corridor.
4. Connect the phone over USB. Check that the car stops when the phone is unplugged.
5. Add the MQ-4 and BME280 and draw their readings on the map.
6. Add self-driving, then the safe return.
7. Run the full test in a mock tunnel.

## Results to report

- Map error in cm against a tape measure
- Distance driven without help
- Success rate of the safe return over 20 runs
- Object detections missed
- Running time
