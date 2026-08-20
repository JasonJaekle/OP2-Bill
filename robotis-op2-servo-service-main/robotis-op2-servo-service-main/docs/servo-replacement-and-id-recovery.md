---
title: Replace and Re-Identify an OP2 MX-28 Servo
description: Verified field procedure for replacing, discovering, re-identifying, and validating an MX-28 servo on a ROBOTIS DARwIn-OP or OP2
ms.date: 2026-08-18
ms.topic: how-to
keywords:
  - ROBOTIS OP2
  - DARwIn-OP
  - MX-28
  - DYNAMIXEL ID
  - CM-730
  - dxl_monitor
estimated_reading_time: 15
---

## Applicability

Use this procedure only for a ROBOTIS DARwIn-OP/OP2 with MX-28 actuators,
DYNAMIXEL Protocol 1.0, a CM-730, and the installed ROBOTIS `dxl_monitor` shown
below.

```text
/robotis/Linux/project/dxl_monitor/dxl_monitor
```

The verified control-table values are:

| Setting | Address | OP2 value | Factory MX-28 value |
| --- | --- | --- | --- |
| Actuator ID | `3` | Joint-specific | `1` |
| Baud rate | `4` | `1` (`1 Mbps`) | `34` (`57,600 bps`) |

> [!WARNING]
> Do not use a MyCobot register map for this robot. Do not connect or disconnect
> DYNAMIXEL cables while power is applied. A duplicate ID can make writes reach
> the wrong actuator, so perform ID recovery with one actuator electrically
> isolated.

## Joint ID map

| ID | Joint | ID | Joint |
| --- | --- | --- | --- |
| `1` | Right shoulder pitch | `2` | Left shoulder pitch |
| `3` | Right shoulder roll | `4` | Left shoulder roll |
| `5` | Right elbow | `6` | Left elbow |
| `7` | Right hip yaw | `8` | Left hip yaw |
| `9` | Right hip roll | `10` | Left hip roll |
| `11` | Right hip pitch | `12` | Left hip pitch |
| `13` | Right knee | `14` | Left knee |
| `15` | Right ankle pitch | `16` | Left ankle pitch |
| `17` | Right ankle roll | `18` | Left ankle roll |
| `19` | Head pan | `20` | Head tilt |
| `200` | CM-730 sub-controller | | |

The leg branches are useful when diagnosing wiring:

```text
Right leg: 7 -> 9 -> 11 -> 13 -> 15 -> 17
Left leg:  8 -> 10 -> 12 -> 14 -> 16 -> 18
```

A group of consecutive downstream failures usually indicates the cable or
connector immediately before the first failed actuator. It does not prove that
all actuators in the group have bad IDs.

## Safety conditions

Complete these conditions before opening DXL Monitor:

1. Place the robot in a stable, supported position.
2. Keep the feet unloaded and prevent a leg from falling when torque is off.
3. Keep hands clear of joints whenever robot power is on.
4. Do not run the demo, walking tuner, action editor, or offset tuner.
5. Do not enable torque during discovery or ID recovery.
6. Keep physical power control within reach.
7. Record the intended joint and target ID before writing EEPROM.

## Establish a baseline scan

Connect to the robot. Enter the password directly at the SSH prompt, never in a
script or documentation.

```bash
ssh robotis@192.168.123.1
```

Confirm that no motion program or serial owner is active:

```bash
motion_tools='demo|walk_tuner|action_editor|offset_tuner|dxl_monitor'
ps -eo pid,user,comm,args \
  | grep -E \
    "[/]($motion_tools)|[[:space:]]($motion_tools)([[:space:]]|$)" \
  | grep -v grep \
  || true
fuser /dev/ttyUSB0 2>/dev/null || true
```

Stop and identify the owner if either command reports a relevant process or PID.
Do not launch a second program against `/dev/ttyUSB0`.

Start DXL Monitor:

```bash
cd /robotis/Linux/project/dxl_monitor
./dxl_monitor
```

The monitor performs a scan at startup. Run a second scan for a stable baseline:

```text
scan
```

Record all failed and unexpected IDs. On a healthy complete robot, IDs `1-20`
and `200` respond.

Exit without making changes:

```text
exit
```

## Isolate the replacement actuator

1. Shut Ubuntu down cleanly.

   ```bash
   sudo shutdown -h now
   ```

2. Wait for SSH to disconnect and the computer to halt.
3. Switch off physical robot power.
4. Confirm all LEDs are dark.
5. Disconnect the normal actuator chains from the CM-730.
6. Connect only the replacement MX-28 to a CM-730 TTL port.
7. Check connector orientation, seating, cable condition, and pin position.
8. Support the loose actuator or attached limb so it cannot rotate or fall.
9. Apply robot power and wait for Ubuntu to boot.

> [!CAUTION]
> The recovery write sequence is safe only when the intended replacement is the
> sole MX-28 on the bus. CM-730 ID `200` will also remain visible.

## Discover the actuator at the normal baud rate

Reconnect over SSH, repeat the serial-owner check, and start DXL Monitor.

At the normal OP2 bus rate, run:

```text
scan
```

If one actuator ID appears, select it and inspect its control table:

```text
id <CURRENT_ID>
d
```

Confirm all of the following before writing:

* `MODEL_NUMBER` is `29` for an MX-28
* `TORQUE_ENABLE` is `0`
* The responding unit is the physically isolated actuator
* No second actuator ID responds

If the actuator is present at `1 Mbps`, continue at
[Assign the target ID](#assign-the-target-id).

## Discover a factory-baud actuator

Use this section only when the isolated actuator does not respond at any ID on
the normal bus.

At startup, DXL Monitor selects CM-730 ID `200`. Confirm the prompt reads
`[ID:200(SUB_BOARD)]`, then change the CM-730 bus baud to the MX-28 factory
value:

```text
wr 4 34
```

Run a scan:

```text
scan
```

A factory-new MX-28 normally appears as ID `1`. Select it and dump the table:

```text
id 1
d
```

Require these values before continuing:

```text
MODEL_NUMBER  = 29
ID            = 1
BAUD_RATE     = 34
TORQUE_ENABLE = 0
```

Change only the isolated actuator to the normal OP2 baud value:

```text
wr 4 1
```

The actuator will stop responding because the CM-730 is still communicating at
`57,600 bps`. Select the CM-730 and restore its normal bus baud:

```text
id 200
wr 4 1
```

Verify that the isolated actuator now appears at ID `1` on `1 Mbps`:

```text
scan
id 1
d
```

Stop if the scan does not show exactly one MX-28 plus CM-730 ID `200`.

## Assign the target ID

Before writing, verify that the target ID matches the physical joint using the
ID map. Select the actuator at its current ID, then write EEPROM address `3`:

```text
id <CURRENT_ID>
wr 3 <TARGET_ID>
```

For the two replacements recovered on August 18, 2026, the commands were:

```text
wr 3 11
```

for right hip pitch, and:

```text
wr 3 15
```

for right ankle pitch.

Run a full scan after the write:

```text
scan
```

Verify all of the following:

* The target ID responds
* The old ID no longer responds
* No unexpected ID responds
* CM-730 ID `200` responds

Select the new ID and read the control table:

```text
id <TARGET_ID>
d
```

Confirm the new ID, baud value `1`, torque value `0`, voltage, temperature, and
stationary state. Exit DXL Monitor and SSH:

```text
exit
```

```bash
exit
```

## Restore the full chain

1. Shut Ubuntu down cleanly.
2. Switch off physical robot power after the operating system halts.
3. Confirm all LEDs are dark.
4. Reconnect every DYNAMIXEL branch.
5. Inspect both TTL sockets on each serviced actuator.
6. Check the upstream and downstream cables for full seating.
7. Support the robot and apply power.
8. Do not start the demo or enable torque.

Run two complete scans. Both scans must pass IDs `1-20` and `200`.

If an entire branch disappears, power down and inspect the cable before the
first failed ID. During this repair, failures at IDs `11`, `13`, `15`, and `17`
together were caused by the right-leg connection at or before ID `11`, not by
four incorrect IDs.

## Restore OP2 joint parameters

A factory replacement retains broad factory parameters after its ID and baud
are corrected. After the full chain passes two scans, use the installed
platform command to restore OP2-specific limits and safety settings:

```text
reset all
```

In the verified OP2 build, this command updates communication timing, return
level, joint-specific angle limits, voltage and temperature limits, maximum
torque, and alarm masks for IDs `1-20` and `200`. It does not enable torque or
command motion.

Require every entry to report success, then run another scan:

```text
scan
```

Inspect each replaced servo:

```text
id <TARGET_ID>
d
```

For the serviced joints, the restored limits were:

| ID | Joint | CW limit | CCW limit |
| --- | --- | --- | --- |
| `11` | Right hip pitch | `911` | `2377` |
| `15` | Right ankle pitch | `1229` | `2958` |

Confirm `TORQUE_ENABLE = 0` and compare `PRESENT_POSITION` with the limits.

> [!WARNING]
> Do not enable torque when the present position is outside the configured
> limits. An out-of-range value after replacement indicates incorrect mechanical
> horn or output indexing, even when communication, ID, and baud are correct.

## Align a replacement horn

Power off before removing or installing a horn. Support the limb so its weight
does not rotate the joint.

Use the official DARwIn-OP Assembly Manual:

* Page 8 shows the motor-horn timing mark aligned with the actuator-shaft index
* Page 26 shows the M11 right hip-pitch horn and upper-leg orientation

The manual does not explicitly specify encoder value `2048` for this assembly
step. Follow the physical index marks and the joint-specific orientation drawing,
then verify the encoder electronically before torque is enabled.

After mechanical assembly:

1. Apply power with torque still disabled.
2. Select the serviced ID in DXL Monitor.
3. Run `d` three times.
4. Confirm the position is stable and inside its configured limits.
5. Check voltage, temperature, `MOVING = 0`, and `TORQUE_ENABLE = 0`.

During this repair, M11 progressed from encoder `4`, to `2671-2672`, and finally
to a stable `2155-2157`. Only the final reading was inside its `911-2377` range.
No torque was enabled during those checks.

## Final validation

Complete these checks before any walking or demo program:

1. Verify the physical horn marks and fasteners with power off.
2. Verify two full-chain scans pass.
3. Verify each replacement has the intended ID and baud value `1`.
4. Verify each replacement position is inside its joint-specific limits.
5. Verify torque remains off during inspection.
6. Perform offset or initial-pose validation using the supported ROBOTIS tool.
7. Support or suspend the robot for the first torque and motion test.
8. Keep hands clear and physical power control within reach.
9. Test the initial pose and small joint motions before attempting to walk.

## Troubleshooting

1. If one expected ID is missing while downstream IDs respond, check for a
  wrong baud, wrong or duplicate ID, or a local actuator fault.
2. If an isolated actuator is silent at `1 Mbps`, check factory baud value
  `34`.
3. If an isolated actuator appears as ID `1` at baud `34`, correct its baud
  before assigning its joint ID.
4. If several consecutive branch IDs fail, inspect the upstream cable,
  connector, and branch power.
5. If the new and old IDs both respond, another actuator may remain connected
  or the write may have reached the wrong unit.
6. If position is outside restored limits, keep torque off and correct the
  mechanical horn or output indexing.
7. If voltage or temperature is abnormal, investigate power, loading, wiring,
  and actuator condition.
8. If `/dev/ttyUSB0` has an owner, stop. Do not run DXL Monitor concurrently.
