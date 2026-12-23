# Wiring

This is the planned wiring. It has not been built or tested.

The Raspberry Pi thinks and the ESP32 acts. The ESP32 must stop the motors by itself if the Pi goes silent.

```mermaid
flowchart LR
  L[D500 LiDAR] -->|USB| P[Raspberry Pi 4]
  A[Phone] -->|USB| P
  P <-->|USB| E[ESP32]
  P <-->|Wi-Fi| C[Laptop]
  M[MQ-4 methane] -->|voltage divider| E
  B[BME280] -->|I2C 3.3 V| E
  W[Wheel encoders] --> E
  E --> D[2 × BTS7960 motor drivers]
  D --> G[4 gear motors]
```

| From | To | Connection |
|---|---|---|
| D500 LiDAR | Raspberry Pi | Its USB adapter board, 230400 baud |
| Phone | Raspberry Pi | USB-C cable: detected objects and motion readings |
| ESP32 | Raspberry Pi | USB |
| MQ-4 | ESP32 | Analog output through a voltage divider, to an ADC1 pin |
| BME280 | ESP32 | I2C, 3.3 V |
| Wheel encoders | ESP32 | 2 pins per motor |
| 2 BTS7960 motor drivers | ESP32 | Speed signals, one driver per side |
| Laptop | Raspberry Pi | Wi-Fi: map, video, hazards and stop button |

## Power

```mermaid
flowchart LR
  B[Battery 11.1 V] --> F[Fuse] --> S[Main switch]
  S --> R[Emergency stop relay] --> D[Motor drivers]
  S --> C[5 V 5 A converter] --> E[Pi, ESP32, LiDAR, sensors]
```

The emergency stop cuts only the motors, so the map and readings are kept.

## MQ-4 voltage

The MQ-4 output can reach 5 V, which can damage the ESP32. Use 10 kΩ from the sensor to the pin and 15 kΩ from the pin to ground, which gives at most 3 V. Use an ADC1 pin, because the ADC2 pins do not work while the ESP32 uses Wi-Fi.
