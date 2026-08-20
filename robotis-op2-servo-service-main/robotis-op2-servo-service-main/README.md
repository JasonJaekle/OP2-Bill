---
title: ROBOTIS OP2 Servo Service
description: Field notes and verified procedures for replacing and re-identifying MX-28 servos in a ROBOTIS DARwIn-OP or OP2
ms.date: 2026-08-18
ms.topic: overview
keywords:
  - ROBOTIS OP2
  - DARwIn-OP
  - DYNAMIXEL
  - MX-28
  - servo replacement
---

## Scope

This repository records the servo replacement and ID recovery work completed
on a ROBOTIS DARwIn-OP/OP2 on August 18, 2026. It covers the original MX-28 actuator
bus, DYNAMIXEL Protocol 1.0, the CM-730 sub-controller, and the installed
`dxl_monitor` utility.

It does not apply to Elephant Robotics MyCobot servos or newer DYNAMIXEL models
without first verifying their control tables and protocol versions.

## Verified robot

| Item | Verified value |
| --- | --- |
| Platform | ROBOTIS DARwIn-OP/OP2 |
| Robot address | `192.168.123.1` |
| SSH account | `robotis` |
| Operating system | Ubuntu 12.04.5 LTS, kernel `3.2.66-op2` |
| Actuators | MX-28, model number `29`, firmware `41` |
| Protocol | DYNAMIXEL Protocol 1.0 |
| Sub-controller | CM-730, ID `200` |
| Normal bus speed | `1 Mbps`, baud register value `1` |
| Factory MX-28 speed | `57,600 bps`, register value `34` |
| Servo ID address | EEPROM address `3` |
| Baud-rate address | EEPROM address `4` |

The installed monitor is
`/robotis/Linux/project/dxl_monitor/dxl_monitor`.

## Work completed

Two replacement MX-28 actuators were found in factory-default state at ID `1`
and baud value `34`. They were electrically isolated and recovered as follows:

| Target ID | Joint | Final state |
| --- | --- | --- |
| `11` | Right hip pitch | ID `11`, baud `1`, limits `911-2377` |
| `15` | Right ankle pitch | ID `15`, baud `1`, limits `1229-2958` |

After reconnecting the robot, an upstream right-leg cable interruption was found
because IDs `11`, `13`, `15`, and `17` failed together. Reseating the branch
restored communication. Two complete scans then passed IDs `1-20` and CM-730 ID
`200`.

The platform `reset all` command restored joint-specific OP2 parameters without
enabling torque. ID `11` initially reported an unsafe encoder value of `4`. Its
horn was mechanically re-indexed using the official assembly marks. The final
read-only check was stable at `2155-2157`, inside its configured range. ID `15`
was stable at `2281`, inside its configured range.

> [!IMPORTANT]
> An encoder value inside the configured limits confirms that the actuator is no
> longer in an immediately invalid position. It does not replace visual horn-mark
> inspection, offset calibration, or a supported low-risk motion test.

## Procedure

Follow [Servo replacement and ID recovery](docs/servo-replacement-and-id-recovery.md)
for the complete workflow, safety gates, command sequence, ID map, verification,
and troubleshooting guidance.

## Official references

* [ROBOTIS DARwIn-OP documentation](https://emanual.robotis.com/docs/en/platform/op/)
* [ROBOTIS MX-28 documentation](https://emanual.robotis.com/docs/en/dxl/mx/mx-28/)
* [DARwIn-OP Assembly Manual](https://www.robotis.com/service/download.php?no=776)
* [ROBOTIS-GIT organization](https://github.com/ROBOTIS-GIT)

The Assembly Manual shows general horn-to-shaft alignment on page 8 and the M11
right hip-pitch horn orientation on page 26.
