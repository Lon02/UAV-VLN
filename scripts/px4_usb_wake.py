#!/usr/bin/env python3
"""Wake a wedged PX4 CUAV V5+ USB CDC link without physically unplugging the cable.

Uses /etc/udev/rules.d/99-px4-usb-reset.rules (dialout 0660 on 26ac:0032), no sudo needed.
Safe no-op if MAVLink bytes are already arriving or if mavros_node is already running.
"""
import fcntl
import glob
import os
from pathlib import Path
import subprocess
import sys
import time

VENDOR = '26ac'
PRODUCT = '0032'
USBDEVFS_RESET = 0x5514
SERIAL_BY_ID = Path('/dev/serial/by-id/usb-3D_Robotics_PX4_FMU_v5.x_0-if00')


def mavros_running():
    return subprocess.run(['pgrep', '-x', 'mavros_node'], stdout=subprocess.DEVNULL).returncode == 0


def find_usb_devnode():
    for vfile in glob.glob('/sys/bus/usb/devices/*/idVendor'):
        d = Path(vfile).parent
        try:
            if d.joinpath('idVendor').read_text().strip() == VENDOR and \
               d.joinpath('idProduct').read_text().strip() == PRODUCT:
                bus = int(d.joinpath('busnum').read_text().strip())
                dev = int(d.joinpath('devnum').read_text().strip())
                return f'/dev/bus/usb/{bus:03d}/{dev:03d}'
        except OSError:
            continue
    return None


def serial_has_traffic(timeout_s=0.8):
    if not SERIAL_BY_ID.exists():
        return False
    try:
        import serial
        with serial.Serial(str(SERIAL_BY_ID), 921600, timeout=timeout_s) as port:
            port.dtr = True
            port.rts = True
            return len(port.read(16)) > 0
    except Exception:
        return False


def main():
    force = '--force' in sys.argv[1:]
    if mavros_running():
        return 0
    if not force and serial_has_traffic(0.8):
        return 0
    devnode = find_usb_devnode()
    if not devnode:
        return 0
    print(f'检测到 PX4 USB 串口无数据，正在软件复位 {devnode}（无需拔插线）…', flush=True)
    try:
        fd = os.open(devnode, os.O_WRONLY)
        try:
            fcntl.ioctl(fd, USBDEVFS_RESET, 0)
        finally:
            os.close(fd)
    except OSError as exc:
        print(f'PX4 USB 软件复位失败 ({exc})，请检查 99-px4-usb-reset.rules 或手动重插 USB。',
              file=sys.stderr, flush=True)
        return 1
    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if SERIAL_BY_ID.exists() and serial_has_traffic(0.5):
            print('PX4 USB 已自动唤醒。', flush=True)
            return 0
        time.sleep(0.2)
    print('PX4 USB 复位后 5 s 内仍未收到数据，请确认飞控已正常上电。', file=sys.stderr, flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
