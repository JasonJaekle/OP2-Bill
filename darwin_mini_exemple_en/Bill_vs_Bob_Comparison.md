# Bill vs Bob — ROBOTIS Family Comparison

Bill (ROBOTIS-OP2) and Bob (ROBOTIS MINI) are siblings in the Dynamixel humanoid ecosystem.

## Hardware Comparison

| Feature | Bill (ROBOTIS-OP2) | Bob (ROBOTIS MINI) |
|---------|-------------------|-------------------|
| **Height** | ~45.5cm | ~26.5cm |
| **Weight** | ~2.9kg | ~0.6kg |
| **Joints** | 20 (MX-28) | 16 (XL-320) |
| **Servo Torque** | 2.5 N·m | 0.39 N·m |
| **Controller** | Intel Atom PC + CM-740 | OpenCM9.04-C |
| **OS** | Linux (onboard) | Bare-metal firmware |
| **Camera** | USB camera (onboard) | None (stock) |
| **Microphones** | 2x (left/right ear) | None |
| **Gyro/Accel** | 3-axis each (CM-740) | None (stock) |
| **Battery** | 11.1V 3S LiPo | 7.4V 2S LiPo (LB-041) |
| **WiFi** | 802.11n built-in | BT-210 (Bluetooth 2.1) |
| **Autonomy** | Fully autonomous | Requires external PC |
| **Price Range** | $$$$ (research platform) | $ (educational) |

## Communication Protocol Comparison

| Feature | Bill | Bob |
|---------|------|-----|
| **Protocol** | Dynamixel 1.0 | Dynamixel 2.0 (custom firmware) |
| **Bus** | TTL (via CM-740) | TTL (via OpenCM9.04) |
| **Bus Speed** | 1Mbps | 1Mbps |
| **PC Connection** | Ethernet/WiFi/SSH | USB serial (COM9) |
| **Packet Header** | 0xFF 0xFF | 0xAA 0x55 (custom) |

## Software Ecosystem

| Feature | Bill | Bob |
|---------|------|-----|
| **Programming** | C++ on Linux (onboard) | Python on PC → USB → firmware |
| **Motion Format** | Binary `.bin` (256 pages × 7 steps) | `.mtnx` (RoboPlus) or JSON |
| **Task Format** | C++ programs | `.tsk` (RoboPlus) or Python scripts |
| **Motion Editor** | Action Editor (CLI, onboard) | RoboPlus Motion (Windows) |
| **Walking** | Built-in Walking class | Must be custom-programmed |
| **Vision** | OpenCV / ColorFinder (onboard) | Not available (no camera) |
| **SDK** | DynamixelSDK (C++/Python) | Custom opencm_driver.py |

## Key Architectural Difference

```
BILL (autonomous):
┌─────────────────────────────┐
│  Bill's onboard Linux PC    │
│  ┌─────┐ ┌──────┐ ┌─────┐  │
│  │Brain│ │Camera│ │WiFi │  │ ← All processing happens HERE
│  └──┬──┘ └──────┘ └──┬──┘  │
│     │                 │     │
│     ▼                 ▼     │
│  CM-740 → Servos    Network │
└─────────────────────────────┘
      Remote GUI connects via WiFi

BOB (tethered):
┌──────────────┐    USB     ┌──────────────┐
│  Your PC     │◄──────────►│  Bob         │
│  (Python)    │  (COM9)    │  (OpenCM9.04)│
│  Brain here  │            │  Servos only │
└──────────────┘            └──────────────┘
```

**Bill runs his own brain** — programs execute on his onboard Linux PC. Your remote GUI connects over the network to send high-level commands.

**Bob is a puppet** — the Python script on your Windows PC is Bob's brain. Every servo command travels over USB.

## What They Share

1. **Dynamixel ecosystem** — Same family of smart servos, same concept of ID-addressed bus
2. **Motion concepts** — Keyframe-based poses, timed transitions, linked pages
3. **ROBOTIS tooling** — RoboPlus suite can edit motions for both (different formats)
4. **Humanoid structure** — Same joint naming conventions (shoulder, elbow, hip, knee, ankle)

## What's Different for Development

| Task | Bill Approach | Bob Approach |
|------|--------------|--------------|
| **Move a servo** | C++ on Bill's Linux: `cm730.WriteWord(id, addr, val)` | Python on PC: `driver.write_position(id, pos)` |
| **Play motion** | `Action::Start(page_number)` | `driver.play_motion(motion_data)` |
| **Walk** | `Walking::GetInstance()->Start()` with params | Custom phased movement sequences |
| **See** | `LinuxCamera` + `ColorFinder` onboard | Not available (no camera) |
| **Hear** | CM-740 mic registers + Linux audio | Not available (no mic) |
| **Remote control** | TCP/IP server on Bill, GUI connects via WiFi | Direct USB serial from PC |
| **Battery check** | Read CM-740 register 0x32 | Read servo voltage via firmware cmd |

## Strategy for Bill's Mission

Based on your goals in `Bill'smission.md`:

### 1. Remote Control GUI

**Approach**: Create a Python (tkinter/PyQt) or web-based GUI on your PC that connects to Bill over WiFi.

- Bill runs a TCP command server (C++ or Python via DynamixelSDK)
- GUI sends commands: stand, sit, wave, kick, walk forward/back/left/right
- Camera feed: embed `http://BILL_IP:8080` MJPEG stream in the GUI
- Battery: Bill periodically sends voltage readings to GUI

### 2. Walking (Directional Control)

**Approach**: Use the built-in Walking class — it already handles balance, gait, and IMU feedback.

- Forward: `X_MOVE_AMPLITUDE = +15`
- Backward: `X_MOVE_AMPLITUDE = -15`
- Turn left: `A_MOVE_AMPLITUDE = +10`
- Turn right: `A_MOVE_AMPLITUDE = -10`
- Stop: `Walking::Stop()`

### 3. Camera Streaming

**Approach**: Already built in. MJPEG streamer runs on port 8080.

- View in any browser: `http://192.168.123.1:8080`
- Embed in GUI as an image stream
- For face recognition: use OpenCV on Bill or stream frames to your PC

### 4. Voice Commands

**Approach**: Bill has 2 microphones. Options:

- **Onboard**: Install a speech recognition library on Bill's Linux (limited by Atom CPU)
- **Cloud/PC**: Stream audio to your PC or a cloud speech API for processing
- **Keyword spotting**: Lightweight on-device models (Picovoice, Snowboy) for wake words

### 5. Face Recognition

**Approach**: Use OpenCV's face detection on Bill's onboard camera.

- Haar cascades for detection (lightweight, runs on Atom)
- For recognition (who is this?), train a simple model or stream to PC with dlib/face_recognition

### 6. Battery Alerts

**Approach**: Read voltage register in your control loop, alert when low.

- Full: 12.6V → Green eyes
- Good: 11.1V → Blue eyes (default)
- Low: 10.5V → Red eyes + send alert to GUI
- Critical: 9.9V → Sit down + shut off servos

## Files in This Folder

| File | Description |
|------|-------------|
| `Bill'smission.md` | Your goals and requirements for Bill |
| `Bill_ROBOTIS_OP2_Reference.md` | Complete hardware/software reference |
| `Bill_Programming_Guide.md` | How to program Bill (framework, classes, examples) |
| `Bill_vs_Bob_Comparison.md` | This file — comparison and strategy |
| `DARWIN-MINI_Default_en.mtnx` | Bob's default motions (NOT for Bill) |
| `DARWIN-MINI_Example_en.tsk` | Bob's example tasks (NOT for Bill) |

The `.mtnx` and `.tsk` files are **Bob's** (DARWIN-MINI) example files from RoboPlus. Bill uses a different binary format (`motion_4096.bin`) stored on his onboard Linux filesystem at `/darwin/Data/`.
