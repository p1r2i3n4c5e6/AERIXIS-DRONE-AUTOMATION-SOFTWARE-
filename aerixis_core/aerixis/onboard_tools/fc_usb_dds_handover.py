#!/usr/bin/env python3
"""Hand the flight controller's USB port from MAVLink to uXRCE-DDS (AERIXIS, 2026-11-06).

PX4 (V6X-RT, PX4 1.17) has one USB serial port. With SYS_USB_AUTO=2 (or 1) PX4 starts MAVLink on it
when a cable is plugged in, so QGroundControl works as usual. PX4 cannot detect a DDS agent by
itself, so the Pi does the switch before starting its agent:

  1. listen on the USB port for a PX4 heartbeat (sending our own, which also wakes SYS_USB_AUTO=1);
  2. over the MAVLink shell: start uxrce_dds_client on the USB port, then stop MAVLink on it;
  3. exit, so the caller can start MicroXRCEAgent on the same port.

No heartbeat within --wait seconds means the port already carries DDS (an earlier handover, or an
SD-card extras.txt with SYS_USB_AUTO=0): nothing is sent. No PX4 parameter is changed. Exit code is
always 0 unless the port cannot be opened, so the agent starts either way.

After a handover, PX4 keeps DDS on USB until it reboots: to use QGC over USB again, power-cycle the FC.
"""
import argparse
import sys
import time

FC_PORT = '/dev/ttyACM0'   # PX4's own name for its USB port (the only one on V6X-RT)


def log(text):
    print('[fc_usb_dds_handover] ' + text, flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--dev', required=True, help='USB port of the FC on this computer, e.g. /dev/ttyACM0')
    parser.add_argument('--baud', type=int, default=921600)
    parser.add_argument('--wait', type=float, default=4.0, help='seconds to wait for a PX4 heartbeat')
    args = parser.parse_args()
    try:
        from pymavlink import mavutil
    except ImportError:
        log('pymavlink missing: not switching, starting the agent anyway')
        return 0
    try:
        link = mavutil.mavlink_connection(args.dev, baud=args.baud, source_system=254, source_component=191,
                                          autoreconnect=False)
    except Exception as error:   # noqa: BLE001 - any open error: let the agent report it
        log('cannot open {}: {}'.format(args.dev, error))
        return 1

    end = time.monotonic() + args.wait
    beat = 0.0
    heartbeat = None
    while time.monotonic() < end and heartbeat is None:
        if time.monotonic() - beat > 0.5:
            beat = time.monotonic()
            link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
                                    mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        try:
            message = link.recv_match(type='HEARTBEAT', blocking=True, timeout=0.3)
        except Exception:   # noqa: BLE001 - DDS bytes can upset the parser; keep listening
            message = None
        if message is not None and message.get_srcComponent() == 1 and \
                message.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            heartbeat = message
    if heartbeat is None:
        log('no PX4 MAVLink on {}: DDS assumed already running there'.format(args.dev))
        link.close()
        return 0

    log('PX4 MAVLink found on {} (system {}): switching its USB port to uXRCE-DDS'.format(
        args.dev, heartbeat.get_srcSystem()))

    def shell(line):
        data = (line + '\n').encode()
        for offset in range(0, len(data), 70):
            chunk = data[offset:offset + 70]
            link.mav.serial_control_send(mavutil.mavlink.SERIAL_CONTROL_DEV_SHELL,
                                         mavutil.mavlink.SERIAL_CONTROL_FLAG_EXCLUSIVE |
                                         mavutil.mavlink.SERIAL_CONTROL_FLAG_RESPOND, 0, 0,
                                         len(chunk), list(chunk.ljust(70, b'\0')))

    # Start DDS first (still reachable over MAVLink), then free the port from MAVLink. A client that
    # is already running only prints an error.
    shell('')
    time.sleep(0.3)
    shell('uxrce_dds_client start -t serial -d {} -b {}'.format(FC_PORT, args.baud))
    time.sleep(1.0)
    shell('mavlink stop -d {}'.format(FC_PORT))
    time.sleep(0.5)
    link.close()
    log('done: starting the DDS agent')
    return 0


if __name__ == '__main__':
    sys.exit(main())
