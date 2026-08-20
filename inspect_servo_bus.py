#!/usr/bin/env python
"""Inventory Bill's Dynamixel Protocol 1.0 bus without changing servo state."""
from __future__ import print_function

import argparse
import ctypes
import os
import select
import sys
import termios
import time


DEVICE = "/dev/ttyUSB0"
EXPECTED_MODEL = 29
CM740_ID = 200
DXL_POWER_ADDRESS = 24
READDRESS_CONFIRMATION = "READDRESS"

# MX-28 baud register value to BPS (formula: 2,000,000 / (value + 1))
BAUD_REGISTER_TO_BPS = {
    0: 2000000,
    1: 1000000,
    3: 500000,
    4: 400000,
    7: 250000,
    9: 200000,
    16: 115200,
    34: 57600,
    103: 19200,
    207: 9600,
}
TIOCGSERIAL = 0x541E
TIOCSSERIAL = 0x541F
ASYNC_SPD_MASK = 0x1030
ASYNC_SPD_CUST = 0x0030
JOINT_NAMES = {
    1: "R_SH_P", 2: "L_SH_P", 3: "R_SH_R", 4: "L_SH_R",
    5: "R_ELB", 6: "L_ELB", 7: "R_HIP_Y", 8: "L_HIP_Y",
    9: "R_HIP_R", 10: "L_HIP_R", 11: "R_HIP_P", 12: "L_HIP_P",
    13: "R_KNEE", 14: "L_KNEE", 15: "R_ANK_P", 16: "L_ANK_P",
    17: "R_ANK_R", 18: "L_ANK_R", 19: "HEAD_P", 20: "HEAD_T",
}


class SerialStruct(ctypes.Structure):
    """Linux serial_struct used to configure the FTDI custom baud divisor."""

    _fields_ = [
        ("type", ctypes.c_int),
        ("line", ctypes.c_int),
        ("port", ctypes.c_uint),
        ("irq", ctypes.c_int),
        ("flags", ctypes.c_int),
        ("xmit_fifo_size", ctypes.c_int),
        ("custom_divisor", ctypes.c_int),
        ("baud_base", ctypes.c_int),
        ("close_delay", ctypes.c_ushort),
        ("io_type", ctypes.c_byte),
        ("reserved_char", ctypes.c_byte),
        ("hub6", ctypes.c_int),
        ("closing_wait", ctypes.c_ushort),
        ("closing_wait2", ctypes.c_ushort),
        ("iomem_base", ctypes.c_void_p),
        ("iomem_reg_shift", ctypes.c_ushort),
        ("port_high", ctypes.c_uint),
        ("iomap_base", ctypes.c_ulong),
    ]


class SerialPort(object):
    """Minimal Linux serial port adapter for Bill's dependency-free Python 2.7."""

    def __init__(self, device, baud, timeout):
        self.timeout = timeout
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        baud_constant = getattr(termios, "B%d" % baud, None)
        use_custom_divisor = baud_constant is None or baud == 1000000
        attributes = termios.tcgetattr(self.fd)
        attributes[0] = 0
        attributes[1] = 0
        attributes[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attributes[3] = 0
        attributes[4] = termios.B38400 if use_custom_divisor else baud_constant
        attributes[5] = termios.B38400 if use_custom_divisor else baud_constant
        attributes[6][termios.VMIN] = 0
        attributes[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attributes)
        if use_custom_divisor:
            self._set_custom_baud(baud)

    def _set_custom_baud(self, baud):
        """Configure the old FTDI driver using ROBOTIS's custom-divisor method."""
        libc = ctypes.CDLL(None, use_errno=True)
        serial_info = SerialStruct()
        if libc.ioctl(self.fd, TIOCGSERIAL, ctypes.byref(serial_info)) < 0:
            raise OSError(ctypes.get_errno(), "Cannot read FTDI serial settings")
        serial_info.flags &= ~ASYNC_SPD_MASK
        serial_info.flags |= ASYNC_SPD_CUST
        serial_info.custom_divisor = int(serial_info.baud_base / float(baud))
        if serial_info.custom_divisor < 1:
            raise ValueError("Baud rate is too high for the FTDI base clock")
        if libc.ioctl(self.fd, TIOCSSERIAL, ctypes.byref(serial_info)) < 0:
            raise OSError(ctypes.get_errno(), "Cannot set FTDI custom baud divisor")

    def __enter__(self):
        return self

    def __exit__(self, exception_type, exception_value, traceback):
        os.close(self.fd)

    def reset_input_buffer(self):
        """Discard unread input bytes."""
        termios.tcflush(self.fd, termios.TCIFLUSH)

    def write(self, data):
        """Write all packet bytes to the serial device."""
        packet = bytes(data)
        while packet:
            written = os.write(self.fd, packet)
            packet = packet[written:]
        termios.tcdrain(self.fd)

    def read(self, length):
        """Read up to length bytes until the configured timeout expires."""
        data = bytearray()
        deadline = time.time() + self.timeout
        while len(data) < length:
            remaining = deadline - time.time()
            if remaining <= 0:
                break
            readable, _, _ = select.select([self.fd], [], [], remaining)
            if not readable:
                break
            data.extend(os.read(self.fd, length - len(data)))
        return data


def make_packet(servo_id, instruction, parameters):
    """Build a Dynamixel Protocol 1.0 instruction packet."""
    body = [servo_id, len(parameters) + 2, instruction] + parameters
    return bytearray([0xFF, 0xFF] + body + [(~sum(body)) & 0xFF])


def protocol2_crc(data):
    """Calculate a Dynamixel Protocol 2.0 CRC-16 value."""
    crc = 0
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def make_protocol2_packet(servo_id, instruction, parameters):
    """Build a Dynamixel Protocol 2.0 instruction packet."""
    body = [0xFF, 0xFF, 0xFD, 0x00, servo_id, len(parameters) + 3, 0, instruction] + parameters
    crc = protocol2_crc(body)
    return bytearray(body + [crc & 0xFF, crc >> 8])


def read_status(port, servo_id, address, length):
    """Read bytes from one servo and return data plus its status error byte."""
    port.reset_input_buffer()
    port.write(make_packet(servo_id, 2, [address, length]))
    header = port.read(4)
    if len(header) != 4:
        return None
    if header[0:2] != bytearray([0xFF, 0xFF]) or header[2] != servo_id:
        return None
    remaining = header[3]
    payload = port.read(remaining)
    if len(payload) != remaining or remaining < 2:
        return None
    checksum_source = list(header[2:]) + list(payload[:-1])
    if payload[-1] != ((~sum(checksum_source)) & 0xFF):
        return None
    return list(payload[1:-1]), payload[0]


def write_register(port, servo_id, address, values):
    """Write bytes to one Protocol 1.0 control-table address."""
    port.reset_input_buffer()
    port.write(make_packet(servo_id, 3, [address] + values))
    time.sleep(0.05)


def enable_dxl_power(port):
    """Enable and verify the CM-740 Dynamixel power rail."""
    write_register(port, CM740_ID, DXL_POWER_ADDRESS, [1])
    time.sleep(0.3)
    status = read_status(port, CM740_ID, DXL_POWER_ADDRESS, 1)
    if status is None:
        print("CM-740 did not respond after enabling Dynamixel power", file=sys.stderr)
        return False
    data, error = status
    if not data or data[0] != 1 or error:
        print("CM-740 Dynamixel power verification failed", file=sys.stderr)
        return False
    print("Verified CM-740 Dynamixel power ON")
    return True


def factory_reset_servo(device, baud, servo_id):
    """Send RESET instruction to one servo, then verify it returns at factory defaults."""
    # Protocol 1.0 instruction 0x06 resets all EEPROM to factory values (ID=1, baud=34)
    with SerialPort(device, baud, timeout=0.05) as port:
        time.sleep(0.1)
        identity = read_status(port, servo_id, 0, 2)
        if identity is None:
            print("No servo responds at ID %d at %d bps" % (servo_id, baud), file=sys.stderr)
            return 1
        model_data, _ = identity
        model = model_data[0] | (model_data[1] << 8)
        if model != EXPECTED_MODEL:
            print("ID %d is model %d, not an MX-28" % (servo_id, model), file=sys.stderr)
            return 1
        print("Sending FACTORY RESET to ID %d at %d bps" % (servo_id, baud))
        port.reset_input_buffer()
        port.write(make_packet(servo_id, 6, []))
        time.sleep(1.0)  # servo reboots after reset
    # After reset the servo is at factory defaults: ID 1, baud 34 (57600)
    with SerialPort(device, 57600, timeout=0.1) as port:
        time.sleep(0.1)
        identity = read_status(port, 1, 0, 5)
        if identity is None:
            print("Servo did not reappear at ID 1 / 57600 bps after reset", file=sys.stderr)
            return 1
        data, error = identity
        restored_id = data[3]
        restored_baud = data[4]
        if restored_id != 1 or restored_baud != 34 or error:
            print("Post-reset: ID=%d baud_reg=%d error=0x%02X (expected ID=1 baud_reg=34 error=0x00)"
                  % (restored_id, restored_baud, error), file=sys.stderr)
            return 1
    print("Factory reset confirmed: servo now at ID 1, baud register 34 (57600 bps), error 0x00")
    return 0


def dump_servo(device, baud, servo_id):
    """Print all EEPROM-relevant registers for a servo (for recording state before writes)."""
    with SerialPort(device, baud, timeout=0.05) as port:
        time.sleep(0.1)
        enable_dxl_power(port)  # always needed; ignore failure (power may already be on)
        registers = read_registers(port, servo_id)
    if registers is None:
        print("No MX-28 responds at ID %d at %d bps" % (servo_id, baud), file=sys.stderr)
        return 1
    print("--- Servo state dump (ID %d @ %d bps) ---" % (servo_id, baud))
    print("  Model number : %d" % registers["model"])
    print("  Firmware ver : %d" % registers["firmware"])
    print("  ID (addr 3)  : %d" % registers["id"])
    print("  Baud reg (4) : %d  (%d bps)" % (
        registers["baud_register"],
        BAUD_REGISTER_TO_BPS.get(registers["baud_register"], -1)))
    print("  Return delay : %d  (%d us)" % (registers["return_delay"], registers["return_delay"] * 2))
    print("  Status lvl   : %d" % registers["status_return_level"])
    print("  Alarm LED    : 0x%02X" % registers["alarm_led"])
    print("  Alarm shutdown: 0x%02X" % registers["alarm_shutdown"])
    print("  Torque enable: %s" % ("ON" if registers["torque"] else "OFF"))
    print("  Error bits   : 0x%02X" % registers["error"])
    print("")
    print("  Undo commands (if needed after changes):")
    print("    Baud : python inspect_servo_bus.py --baud <new_bps> --set-baud <id> %d --confirm READDRESS"
          % registers["baud_register"])
    print("    ID   : python inspect_servo_bus.py --baud <bps>     --set-id  <new_id> %d --confirm READDRESS"
          % registers["id"])
    print("    Full : python inspect_servo_bus.py --baud <bps>     --factory-reset %d  --confirm READDRESS"
          % servo_id)
    return 0


def rebaud_servo(device, old_baud, servo_id, new_baud_register):
    """Change a servo's baud rate register, then verify at the new baud."""
    new_bps = BAUD_REGISTER_TO_BPS.get(new_baud_register)
    if new_bps is None:
        print("Unknown baud register value %d" % new_baud_register, file=sys.stderr)
        return 1
    with SerialPort(device, old_baud, timeout=0.05) as port:
        time.sleep(0.1)
        identity = read_status(port, servo_id, 0, 2)
        if identity is None:
            print("No servo responds at ID %d at %d bps" % (servo_id, old_baud), file=sys.stderr)
            return 1
        model_data, _ = identity
        model = model_data[0] | (model_data[1] << 8)
        if model != EXPECTED_MODEL:
            print("ID %d is model %d, not an MX-28" % (servo_id, model), file=sys.stderr)
            return 1
        print("Found MX-28 at ID %d, %d bps; writing baud register %d (%d bps)"
              % (servo_id, old_baud, new_baud_register, new_bps))
        write_register(port, servo_id, 4, [new_baud_register])
    # Reopen at the new baud to verify the change took effect
    with SerialPort(device, new_bps, timeout=0.05) as port:
        time.sleep(0.1)
        identity = read_status(port, servo_id, 0, 5)
        if identity is None:
            print("Servo did not respond at new baud %d bps; change may not have applied"
                  % new_bps, file=sys.stderr)
            return 1
        data, error = identity
        stored_baud_reg = data[4]
        if stored_baud_reg != new_baud_register or error:
            print("ID %d: baud register reads %d (expected %d), error 0x%02X"
                  % (servo_id, stored_baud_reg, new_baud_register, error), file=sys.stderr)
            return 1
    print("Verified ID %d now at %d bps (register %d)" % (servo_id, new_bps, new_baud_register))
    return 0


def readdress_servo(port, current_id, new_id):
    """Change a servo ID after checking that the destination is unused."""
    source = read_registers(port, current_id)
    if source is None:
        print("No validated MX-28 responds at source ID %d" % current_id, file=sys.stderr)
        return 1
    if source["model"] != EXPECTED_MODEL:
        print("Source ID %d is model %d, not an MX-28" % (
            current_id, source["model"]), file=sys.stderr)
        return 1
    if read_status(port, new_id, 0, 2) is not None:
        print("Destination ID %d is already occupied; refusing to write" % new_id, file=sys.stderr)
        return 1

    print("Disabling torque at ID %d" % current_id)
    write_register(port, current_id, 24, [0])
    print("Changing ID %d to ID %d" % (current_id, new_id))
    write_register(port, current_id, 3, [new_id])

    old_identity = read_status(port, current_id, 0, 2)
    new_identity = read_status(port, new_id, 0, 2)
    if old_identity is not None or new_identity is None:
        print("ID change could not be verified; leave power off and inspect the bus", file=sys.stderr)
        return 1
    model_data, error = new_identity
    model = model_data[0] | (model_data[1] << 8)
    if model != EXPECTED_MODEL or error:
        print("ID %d responded with model %d and error 0x%02X" % (
            new_id, model, error), file=sys.stderr)
        return 1
    print("Verified MX-28 at ID %d; torque remains OFF" % new_id)
    return 0


def read_registers(port, servo_id):
    """Read the MX-28 EEPROM and selected RAM registers used by Bill."""
    identity = read_status(port, servo_id, 0, 6)
    settings = read_status(port, servo_id, 16, 3)
    state = read_status(port, servo_id, 24, 2)
    if identity is None or settings is None or state is None:
        return None
    identity_data, identity_error = identity
    settings_data, settings_error = settings
    state_data, state_error = state
    return {
        "model": identity_data[0] | (identity_data[1] << 8),
        "firmware": identity_data[2],
        "id": identity_data[3],
        "baud_register": identity_data[4],
        "return_delay": identity_data[5],
        "status_return_level": settings_data[0],
        "alarm_led": settings_data[1],
        "alarm_shutdown": settings_data[2],
        "torque": state_data[0],
        "led": state_data[1],
        "error": identity_error | settings_error | state_error,
    }


def read_protocol2_identity(port, servo_id):
    """Ping one Protocol 2.0 device and return its model and firmware."""
    port.reset_input_buffer()
    port.write(make_protocol2_packet(servo_id, 1, []))
    header = port.read(7)
    if len(header) != 7 or header[0:4] != bytearray([0xFF, 0xFF, 0xFD, 0x00]):
        return None
    if header[4] != servo_id:
        return None
    remaining = header[5] | (header[6] << 8)
    payload = port.read(remaining)
    if len(payload) != remaining or remaining < 7 or payload[0] != 0x55:
        return None
    packet = list(header) + list(payload)
    expected_crc = packet[-2] | (packet[-1] << 8)
    if protocol2_crc(packet[:-2]) != expected_crc:
        return None
    return {
        "model": payload[2] | (payload[3] << 8),
        "firmware": payload[4],
        "error": payload[1],
    }


def scan_protocol2_bus(port, first_id, last_id):
    """Scan an inclusive ID range for Protocol 2.0 devices."""
    found = {}
    print("ID  Joint     Model FW Error")
    print("--  --------  ----- -- -----")
    for servo_id in range(first_id, last_id + 1):
        identity = read_protocol2_identity(port, servo_id)
        if identity is None:
            continue
        found[servo_id] = identity
        print("%2d  %-8s  %5d %2d  0x%02X" % (
            servo_id,
            JOINT_NAMES.get(servo_id, "UNMAPPED"),
            identity["model"],
            identity["firmware"],
            identity["error"],
        ))
    return found


def scan_bus(port, first_id, last_id):
    """Scan an inclusive ID range and print validated servo configuration."""
    found = {}
    print("ID  Joint     Model FW BaudReg Delay Return Alarm Torque Error")
    print("--  --------  ----- -- ------- ----- ------ ----- ------ -----")
    for servo_id in range(first_id, last_id + 1):
        registers = read_registers(port, servo_id)
        if registers is None:
            continue
        found[servo_id] = registers
        print("%2d  %-8s  %5d %2d %7d %5d %6d  0x%02X %6s  0x%02X" % (
            servo_id,
            JOINT_NAMES.get(servo_id, "UNMAPPED"),
            registers["model"],
            registers["firmware"],
            registers["baud_register"],
            registers["return_delay"],
            registers["status_return_level"],
            registers["alarm_shutdown"],
            "ON" if registers["torque"] else "OFF",
            registers["error"],
        ))
    return found


def create_parser():
    """Create the command-line parser."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default=DEVICE)
    parser.add_argument("--baud", type=int, default=1000000)
    parser.add_argument("--first-id", type=int, default=1)
    parser.add_argument("--last-id", type=int, default=253)
    parser.add_argument("--protocol", type=int, choices=(1, 2), default=1)
    parser.add_argument("--power-on", action="store_true",
                        help="Enable and verify the CM-740 Dynamixel power rail")
    parser.add_argument("--set-id", nargs=2, type=int, metavar=("CURRENT", "NEW"))
    parser.add_argument("--set-baud", nargs=2, type=int, metavar=("SERVO_ID", "BAUD_REGISTER"),
                        help="Change servo baud register (e.g. --set-baud 1 1 sets ID 1 to 1 Mbps)")
    parser.add_argument("--factory-reset", type=int, metavar="SERVO_ID",
                        help="Reset one servo to factory defaults (ID=1 baud=57600); requires --confirm")
    parser.add_argument("--dump", type=int, metavar="SERVO_ID",
                        help="Print current EEPROM state and undo commands for one servo")
    parser.add_argument("--confirm", help="Required confirmation word for EEPROM writes")
    return parser


def main():
    """Open the serial bus, inventory it, and report motion-map problems."""
    args = create_parser().parse_args()
    if not 0 <= args.first_id <= args.last_id <= 253:
        print("ID range must be between 0 and 253", file=sys.stderr)
        return 2
    if args.dump is not None:
        return dump_servo(args.device, args.baud, args.dump)
    if args.factory_reset is not None:
        if args.confirm != READDRESS_CONFIRMATION:
            print("Refusing factory reset without --confirm %s" % READDRESS_CONFIRMATION, file=sys.stderr)
            return 2
        return factory_reset_servo(args.device, args.baud, args.factory_reset)
    if args.set_baud:
        servo_id, new_baud_reg = args.set_baud
        if args.confirm != READDRESS_CONFIRMATION:
            print("Refusing EEPROM write without --confirm %s" % READDRESS_CONFIRMATION, file=sys.stderr)
            return 2
        if new_baud_reg not in BAUD_REGISTER_TO_BPS:
            print("Baud register %d is not a known MX-28 value; valid: %s"
                  % (new_baud_reg, sorted(BAUD_REGISTER_TO_BPS)), file=sys.stderr)
            return 2
        return rebaud_servo(args.device, args.baud, servo_id, new_baud_reg)

    if args.set_id:
        current_id, new_id = args.set_id
        if args.protocol != 1:
            print("ID changes are supported only for Protocol 1", file=sys.stderr)
            return 2
        if not 1 <= current_id <= 253 or not 1 <= new_id <= 253 or current_id == new_id:
            print("Source and destination must be different IDs from 1 through 253", file=sys.stderr)
            return 2
        if args.confirm != READDRESS_CONFIRMATION:
            print("Refusing EEPROM write without --confirm %s" % READDRESS_CONFIRMATION, file=sys.stderr)
            return 2
        with SerialPort(args.device, args.baud, timeout=0.05) as port:
            time.sleep(0.1)
            if args.power_on and not enable_dxl_power(port):
                return 1
            return readdress_servo(port, current_id, new_id)

    with SerialPort(args.device, args.baud, timeout=0.025) as port:
        time.sleep(0.1)
        if args.power_on and not enable_dxl_power(port):
            return 1
        if args.protocol == 2:
            found = scan_protocol2_bus(port, args.first_id, args.last_id)
        else:
            found = scan_bus(port, args.first_id, args.last_id)

    if args.protocol == 2:
        print("\nFound: %d validated Protocol 2.0 devices" % len(found))
        return 0 if found else 1

    missing = sorted(set(JOINT_NAMES) - set(found))
    unexpected = sorted(set(found) - set(JOINT_NAMES))
    wrong_model = sorted(
        servo_id for servo_id, data in found.items()
        if servo_id in JOINT_NAMES and data["model"] != EXPECTED_MODEL
    )
    print("\nFound: %d validated devices" % len(found))
    print("Missing expected IDs: %s" % (missing or "none"))
    print("Unexpected IDs: %s" % (unexpected or "none"))
    print("Non-MX-28 expected IDs: %s" % (wrong_model or "none"))
    return 1 if missing or unexpected or wrong_model else 0


if __name__ == "__main__":
    sys.exit(main())