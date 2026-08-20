# Bill — Programming Guide

How to program and control Bill (ROBOTIS-OP2) for remote control, walking, vision, and autonomy.

## Architecture Overview

```
┌─────────────────────────────────────────────────┐
│  Main PC (Intel Atom N2600, Linux)              │
│  ┌───────────┐  ┌──────────┐  ┌─────────────┐  │
│  │MotionMgr  │  │ LinuxCam │  │ LinuxServer │  │
│  │ ├─Action  │  │ (V4L2)   │  │ (TCP/IP)    │  │
│  │ ├─Walking │  └──────────┘  └─────────────┘  │
│  │ └─Head    │        │              │          │
│  └─────┬─────┘        │              │          │
│        │               ▼              ▼          │
│        │         MJPG Streamer   Remote GUI     │
│        ▼         (port 8080)     (your app)     │
│  ┌───────────┐                                  │
│  │ LinuxCM730│ ← USB serial (/dev/ttyUSB0)      │
│  └─────┬─────┘                                  │
└────────┼────────────────────────────────────────┘
         │ Dynamixel Protocol 1.0 (TTL bus)
         ▼
┌─────────────────┐
│   CM-740        │ ← Gyro, Accel, Mics, Voltage
│   (Sub-ctrl)    │
└────────┬────────┘
         │ TTL Bus (1Mbps)
         ▼
┌─────────────────────────────────┐
│  20x MX-28 Servos (IDs 1-20)   │
└─────────────────────────────────┘
```

## Quick Start: Connect and Run

### 1. Power On

1. Insert charged battery (or connect DC adapter)
2. Press power button — head LED turns green, eye LED turns blue
3. Wait for Linux to boot (~30 seconds)

### 2. Connect via SSH

```bash
# Wired LAN (default IP)
ssh darwin@192.168.123.1
# Password: 111111

# Get root access for hardware control
sudo su
# Password: 111111
```

### 3. Kill Demo Program (if running)

```bash
killall demo
```

### 4. Run a Tutorial

```bash
cd /darwin/Linux/project/tutorial/read_write
make        # compile if needed
./read_write
```

## Framework Classes

### MotionManager — Central Motion Controller

Coordinates all motion modules and sends synchronized commands to servos.

```cpp
#include "MotionManager.h"

// Initialize
LinuxCM730 linux_cm730("/dev/ttyUSB0");
CM730 cm730(&linux_cm730);
MotionManager::GetInstance()->Initialize(&cm730);

// Register motion modules
MotionManager::GetInstance()->AddModule((MotionModule*)Action::GetInstance());
MotionManager::GetInstance()->AddModule((MotionModule*)Walking::GetInstance());
MotionManager::GetInstance()->AddModule((MotionModule*)Head::GetInstance());

// Start timer and enable
LinuxMotionTimer::Initialize(MotionManager::GetInstance());
MotionManager::GetInstance()->SetEnable(true);
```

### Action — Motion Page Playback

Plays pre-recorded motion sequences from `motion_4096.bin`.

```cpp
#include "Action.h"

// Load motion file
Action::GetInstance()->LoadFile("/darwin/Data/motion_4096.bin");

// Play a motion by page number
Action::GetInstance()->Start(1);  // page 1 = init (standing)
while(Action::GetInstance()->IsRunning()) usleep(8000);

// Play by name
Action::GetInstance()->Start("hi");  // bowing greet
```

**Key motion pages for Bill's mission:**

| Command | Page | Description |
|---------|------|-------------|
| Stand | 1 | Initial standing pose |
| Sit | 15 | Kneeling position |
| Wave | 4 | Bowing greet |
| Kick R | 12 | Right kick |
| Kick L | 13 | Left kick |

### Walking — Bipedal Locomotion

```cpp
#include "Walking.h"

// Load walking parameters
Walking::GetInstance()->LoadINISettings(ini);

// Enable body joints, disable head (tracked separately)
Walking::GetInstance()->m_Joint.SetEnableHeadOnly(false);

// Set walking parameters
Walking::GetInstance()->X_MOVE_AMPLITUDE = 10.0;   // forward/back (mm)
Walking::GetInstance()->Y_MOVE_AMPLITUDE = 0.0;    // left/right strafe (mm)
Walking::GetInstance()->A_MOVE_AMPLITUDE = 0.0;    // turn (degrees)

// Start/stop walking
Walking::GetInstance()->Start();
// ... robot walks ...
Walking::GetInstance()->Stop();
```

**Walking Parameters:**

| Parameter | Description | Default |
|-----------|-------------|---------|
| X_MOVE_AMPLITUDE | Forward/backward step (mm) | 0 |
| Y_MOVE_AMPLITUDE | Left/right step (mm) | 0 |
| A_MOVE_AMPLITUDE | Turn angle (degrees) | 0 |
| PERIOD_TIME | Full cycle time (ms) | ~600 |
| Z_MOVE_AMPLITUDE | Foot lift height (mm) | ~40 |
| BALANCE_ENABLE | Gyro-based balance | true |
| ARM_SWING_GAIN | Arm swing with walking | 1.0 |

### Head — Pan/Tilt Tracking

```cpp
#include "Head.h"

Head::GetInstance()->Initialize();
Head::GetInstance()->MoveToHome();                    // center head
Head::GetInstance()->MoveByAngle(30.0, -10.0);       // pan 30°, tilt -10°
Head::GetInstance()->MoveByAngleOffset(5.0, 0.0);    // relative move
```

### LinuxCamera — Video Capture

```cpp
#include "LinuxCamera.h"
#include "mjpg_streamer.h"

// Initialize camera
LinuxCamera::GetInstance()->Initialize(0);
LinuxCamera::GetInstance()->LoadINISettings(ini);

// Start MJPEG streaming (accessible at http://IP:8080)
mjpg_streamer* streamer = new mjpg_streamer(320, 240);

// Capture loop
while(1) {
    LinuxCamera::GetInstance()->CaptureFrame();
    streamer->send_image(LinuxCamera::GetInstance()->fbuffer->m_YUVFrame);
}
```

### ColorFinder — Object Detection

```cpp
#include "ColorFinder.h"

// Red ball detection (HSV color space)
ColorFinder* finder = new ColorFinder(356, 15, 50, 10, 0.3, 50.0);
//                                    hue, tol, sat, val, min%, max%

Point2D pos = finder->GetPosition(
    LinuxCamera::GetInstance()->fbuffer->m_HSVFrame);

if(pos.X != -1.0) {
    printf("Ball at: %.0f, %.0f\n", pos.X, pos.Y);
}
```

### CM730 — Direct Servo Access

```cpp
#include "CM730.h"

// Read servo position
int value;
cm730.ReadWord(1, MX28::P_PRESENT_POSITION_L, &value, 0);
printf("Servo 1 position: %d\n", value);

// Write servo position
cm730.WriteWord(1, MX28::P_GOAL_POSITION_L, 2048, 0);

// Read battery voltage
cm730.ReadByte(CM730::P_VOLTAGE, &value, 0);
float voltage = value / 10.0;
printf("Battery: %.1fV\n", voltage);

// Read gyroscope
int gyro_y;
cm730.ReadWord(CM730::P_GYRO_Y_L, &gyro_y, 0);
```

## Network Communication for Remote GUI

Bill has built-in socket classes for TCP/IP communication:

```cpp
#include "LinuxServer.h"

// Server side (on Bill)
LinuxServer server(9999);  // Listen on port 9999
LinuxServer client;
server.accept(client);

// Receive command
unsigned char cmd[256];
int len = client.recv(cmd, 256);

// Send response
client.send((unsigned char*)"OK", 2);
```

### Remote GUI Strategy

For your custom GUI:

1. **Camera feed** — Already available via MJPEG at `http://BILL_IP:8080`
2. **Command channel** — Create a TCP server on Bill that accepts commands
3. **Status feedback** — Send battery voltage, gyro data, walking state back

Example command protocol:

```
CMD_STAND    = 0x01  → Action::Start(1)
CMD_SIT      = 0x02  → Action::Start(15)
CMD_WAVE     = 0x03  → Action::Start(4)
CMD_KICK     = 0x04  → Action::Start(12)
CMD_WALK_FWD = 0x10  → Walking X_MOVE = +15
CMD_WALK_BWD = 0x11  → Walking X_MOVE = -15
CMD_WALK_L   = 0x12  → Walking A_MOVE = +10
CMD_WALK_R   = 0x13  → Walking A_MOVE = -10
CMD_STOP     = 0x1F  → Walking::Stop()
CMD_BATTERY  = 0x20  → Read voltage register, send back
```

## Battery Monitoring

```cpp
// Read from CM-740 register 0x32
int raw_voltage;
cm730.ReadByte(CM730::P_VOLTAGE, &raw_voltage, 0);
float battery_volts = raw_voltage / 10.0;

// 3S LiPo thresholds:
// Full:  12.6V (raw = 126)
// Good:  11.1V (raw = 111)
// Low:   10.5V (raw = 105) ← alert user!
// Critical: 9.9V (raw = 99) ← shut down!

if(battery_volts < 10.5) {
    // Send alert to GUI / flash LEDs
    cm730.WriteWord(CM730::P_LED_EYE_L,
        cm730.MakeColor(31, 0, 0), 0);  // Red eyes = low battery
}
```

## Microphone Access

Bill has 2 microphones (left and right ear) accessible as ADC values:

```cpp
int mic_left, mic_right;
cm730.ReadWord(CM730::P_LEFT_MIC_L, &mic_left, 0);   // Addr 51-52
cm730.ReadWord(CM730::P_RIGHT_MIC_L, &mic_right, 0); // Addr 67-68
// Values: 0-1023 (audio waveform samples)
```

For voice recognition, you would need to either:
- Use the onboard Linux audio system with a speech recognition library
- Stream audio to an external server for processing

## Building Programs

```bash
cd /darwin/Linux/project/tutorial/read_write
make
sudo ./read_write
```

The build system compiles against `/darwin/Framework/` and produces a static library `darwin.a`.

## Tools Available on Bill

| Tool | Path | Use |
|------|------|-----|
| **Action Editor** | `/darwin/Linux/project/action_editor/` | Create/edit motion poses |
| **Walk Tuner** | `/darwin/Linux/project/walk_tuner/` | Tune walking parameters |
| **Offset Tuner** | `/darwin/Linux/project/offset_tuner/` | Calibrate servo offsets |
| **DXL Monitor** | `/darwin/Linux/project/dxl_monitor/` | Diagnose servos |
| **Firmware Installer** | `/darwin/Linux/project/firmware_installer/` | Update CM-740/MX-28 firmware |

## Next Steps for Bill's Mission

| Goal | Approach |
|------|----------|
| Remote GUI control | TCP server on Bill + web/Python GUI on PC |
| Camera streaming | Already built-in (MJPG port 8080) |
| Directional walking | Set Walking X/Y/A_MOVE_AMPLITUDE values |
| Preset motions | Action::Start(page) for stand/sit/wave/kick |
| Battery alerts | Poll CM-740 voltage register, send to GUI |
| Voice commands | Linux audio + speech recognition library |
| Face recognition | OpenCV on Bill's Linux (or stream to PC) |
