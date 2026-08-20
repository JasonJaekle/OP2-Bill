# Bill — ROBOTIS-OP2 (DARwIn-OP2) Reference

Bill is a ROBOTIS-OP2 humanoid robot — Bob's older brother.

## Hardware Specifications

| Component | ROBOTIS-OP2 |
|-----------|-------------|
| **CPU** | Intel Atom N2600 @1.6GHz dual core |
| **RAM** | Up to 4GB DDR3 SO-DIMM (user-replaceable) |
| **Storage** | 32GB half-size mSATA (user-replaceable) |
| **OS** | Linux (32-bit Ubuntu) |
| **WiFi** | 802.11n (2.4GHz) |
| **LAN** | 1 Gbps Ethernet |
| **Height** | ~45.5cm |
| **Weight** | ~2.9kg |
| **Battery** | 11.1V LiPo (hot-swappable) |
| **Camera** | USB camera (head-mounted) |
| **Audio** | 2x microphones (left/right ear), speaker amp |

## Sub-Controller: CM-740

The CM-740 bridges the main PC and all Dynamixel servos.

| Feature | Specification |
|---------|---------------|
| **CPU** | STM32F103RE ARM Cortex (72MHz, 512KB Flash, 64KB SRAM) |
| **Sensors** | 3-axis gyroscope (±500 DPS), 3-axis accelerometer (±4g) |
| **Audio** | 2x microphone inputs (ADC 0-1023) |
| **Voltage** | Supply voltage sensor (value = actual_voltage × 10) |
| **Communication** | USB, Serial, 5x TTL ports for Dynamixel |
| **External** | 3x ADC/I/O ports, LED, Buzzer |
| **Power** | 8V–14.8V input, max 200mA draw |
| **ID** | 200 (0xC8) on the Dynamixel bus |

### Key CM-740 Registers

| Address | Name | Description |
|---------|------|-------------|
| 24 (0x18) | DXL Power | 0=off, 1=on for all servos |
| 25 (0x19) | LED Panel | Back panel LEDs (bit-mask) |
| 26-27 | LED Head | RGB head LED (5-bit per color) |
| 28-29 | LED Eye | RGB eye LED (5-bit per color) |
| 30 | Button | MODE and START button state |
| 38-43 | Gyro Z/Y/X | Gyroscope readings |
| 44-49 | Accel X/Y/Z | Accelerometer readings |
| 50 (0x32) | Voltage | Battery voltage (÷10 for actual V) |
| 51-52 | MIC 1 (Left) | Left microphone ADC (0-1023) |
| 67-68 | MIC 2 (Right) | Right microphone ADC (0-1023) |

## Servo ID Map — 20x Dynamixel MX-28

| ID | Joint | ID | Joint |
|----|-------|----|-------|
| 1 | R Shoulder Pitch | 2 | L Shoulder Pitch |
| 3 | R Shoulder Roll | 4 | L Shoulder Roll |
| 5 | R Elbow | 6 | L Elbow |
| 7 | R Hip Yaw | 8 | L Hip Yaw |
| 9 | R Hip Roll | 10 | L Hip Roll |
| 11 | R Hip Pitch | 12 | L Hip Pitch |
| 13 | R Knee | 14 | L Knee |
| 15 | R Ankle Pitch | 16 | L Ankle Pitch |
| 17 | R Ankle Roll | 18 | L Ankle Roll |
| 19 | Head Pan | 20 | Head Tilt |

### Body Group Definitions

- **Head**: IDs 19, 20
- **Right Arm**: IDs 1, 3, 5
- **Left Arm**: IDs 2, 4, 6
- **Right Leg**: IDs 7, 9, 11, 13, 15, 17
- **Left Leg**: IDs 8, 10, 12, 14, 16, 18

### MX-28 Servo Specs

| Property | Value |
|----------|-------|
| Protocol | Dynamixel 1.0 (half-duplex TTL) |
| Resolution | 4096 positions (0.088° per step) |
| Range | 360° (4096 mode) or 300° (1024 mode) |
| Bus Speed | 1Mbps (default for OP2) |
| Feedback | Position, speed, load, temperature, voltage |

## Connection Methods

### Default Network Settings

| Method | Address | Credentials |
|--------|---------|-------------|
| Wired LAN | 192.168.123.1 | user: `darwin` / pass: `111111` |
| WiFi | DHCP-assigned (check `ifconfig`) | same credentials |
| SSH | `ssh darwin@192.168.123.1` | pass: `111111` |
| VNC | `192.168.123.1` | pass: `111111` |
| Samba | `\\192.168.123.1` | maps root filesystem |
| Camera Stream | `http://192.168.123.1:8080` | no auth |
| Mini HDMI | Direct display output | — |

### Root Access

```bash
sudo su
# password: 111111
```

## File System Layout

```
/darwin/                          # or /robotis/ on OP2
├── Data/
│   ├── motion_4096.bin           # Motion file (12-bit resolution)
│   ├── motion_1024.bin           # Motion file (10-bit resolution)
│   └── config.ini                # Walking/offset settings
├── Linux/
│   ├── build/                    # Build output
│   ├── lib/                      # darwin.a static library
│   └── project/
│       ├── demo/                 # Main demo program
│       ├── action_editor/        # Motion editor (CLI)
│       ├── walk_tuner/           # Walking parameter tuner
│       ├── offset_tuner/         # Servo offset calibration
│       ├── dxl_monitor/          # Dynamixel diagnostic tool
│       ├── firmware_installer/   # Firmware update tool
│       ├── roboplus/             # RoboPlus bridge (TCP/IP)
│       └── tutorial/
│           ├── read_write/       # Servo read/write basics
│           ├── camera/           # Camera capture & streaming
│           ├── color_filtering/  # Color-based object detection
│           ├── head_tracking/    # Head follows colored object
│           ├── ball_following/   # Walk toward ball
│           ├── action_script/    # Play motion sequences
│           └── fsr/              # Force-sensing resistors
└── Framework/
    ├── include/                  # Header files
    └── src/                      # Framework source (C++)
```

## Demo Program Modes

Bill ships with three demo modes (selectable via MODE button):

1. **Autonomous Soccer** — Tracks red ball, walks toward it, kicks
2. **Interactive Motion** — Performs gestures: thank you, introduction, wow, clap, bye
3. **Vision Processing** — Color detection with head tracking

### Default Motion Pages (motion_4096.bin)

| Page | Name | Description |
|------|------|-------------|
| 1 | init | Standing pose |
| 4 | hi | Bowing greet |
| 12 | rk | Right kick |
| 13 | lk | Left kick |
| 15 | sit down | Kneeling pose |
| 23 | d1 | "Yes, go!" gesture |
| 24 | d2 | "Wow!" gesture |
| 27 | d3 | "Oops!" gesture |
| 38-39 | d2 | "Bye bye" (linked pages) |
| 41-47 | talk2 | "Introduction" (linked pages) |
| 54-58 | init | "Clap please" (linked pages) |

## Key Resources

- **e-Manual**: https://emanual.robotis.com/docs/en/platform/op2/getting_started/
- **Source Code**: https://sourceforge.net/projects/darwinop/files/
- **ROS2 Packages**: https://github.com/ROBOTIS-GIT/ROBOTIS-OP2
- **Framework**: https://github.com/ROBOTIS-GIT/ROBOTIS-Framework
- **DynamixelSDK**: https://github.com/ROBOTIS-GIT/DynamixelSDK
- **Hardware Data**: https://github.com/ROBOTIS-GIT/ROBOTIS-OP-Series-Data
