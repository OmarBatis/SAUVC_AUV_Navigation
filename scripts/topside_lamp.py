#!/usr/bin/env python3
"""Poolside tool: set the flare order on the top-side green lamp (firmware/topside_green_light).

    python3 scripts/topside_lamp.py --port /dev/ttyUSB0 R-B-Y     # start sending the order
    python3 scripts/topside_lamp.py --port /dev/ttyUSB0 STOP      # lamp off
    python3 scripts/topside_lamp.py --port /dev/ttyUSB0 TEST      # 1 s blink for aiming
    python3 scripts/topside_lamp.py --print R-B-Y                 # show the bit frame only

No ROS needed (pyserial). The order is validated before it is sent (six permutations of R, Y, B).
"""
import argparse
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/auv_autonomy'))
from auv_autonomy.comms import normalise_order  # noqa: E402
from auv_autonomy.optical_comms import encode_order, BIT_PERIOD  # noqa: E402


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('order', help='R-B-Y style order, STOP or TEST')
    parser.add_argument('--port', default='/dev/ttyUSB0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--print', action='store_true', help='print the frame and exit')
    args = parser.parse_args()
    command = args.order.strip().upper()
    if command not in ('STOP', 'TEST'):
        order = normalise_order(command)
        bits = encode_order(order)
        print('order %s -> frame %s (bit %.1f s, %.1f s per frame)' % (order, ''.join(map(str, bits)), BIT_PERIOD,
                                                                        len(bits) * BIT_PERIOD))
        command = 'ORDER ' + order
    if args.print:
        return
    import serial
    with serial.Serial(args.port, args.baud, timeout=1) as port:
        time.sleep(2.)                                  # Arduino reset on open
        port.write((command + '\n').encode('ascii'))
        reply = port.read_until(b'\n', 200).decode('ascii', errors='replace').strip()
        print('lamp:', reply or '(no reply)')


if __name__ == '__main__':
    main()
