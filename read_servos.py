#!/usr/bin/env python
"""Read current positions of all 20 MX-28 servos on ROBOTIS-OP2."""
import serial, time

NAMES = ['',
    'R_SH_P','L_SH_P','R_SH_R','L_SH_R','R_ELB','L_ELB',
    'R_HIP_Y','L_HIP_Y','R_HIP_R','L_HIP_R','R_HIP_P','L_HIP_P',
    'R_KNEE','L_KNEE','R_ANK_P','L_ANK_P','R_ANK_R','L_ANK_R',
    'HEAD_P','HEAD_T']

ser = serial.Serial('/dev/ttyUSB0', 1000000, timeout=0.1)
time.sleep(0.1)
ser.flushInput()

print("ID  Name      Raw    Degrees")
print("--  --------  ----   -------")
for sid in range(1, 21):
    # DXL 1.0 read packet: present position (addr 36, len 2)
    params = [sid, 4, 2, 36, 2]
    checksum = (~sum(params)) & 0xFF
    pkt = bytearray([0xFF, 0xFF] + params + [checksum])
    ser.flushInput()
    ser.write(pkt)
    time.sleep(0.015)
    resp = ser.read(20)
    if len(resp) >= 7:
        pos = resp[5] | (resp[6] << 8)
        deg = (pos - 2048) * 0.088
        print("%2d  %-8s  %4d   %6.1f" % (sid, NAMES[sid], pos, deg))
    else:
        print("%2d  %-8s  NO RESPONSE (got %d bytes)" % (sid, NAMES[sid], len(resp)))

ser.close()
