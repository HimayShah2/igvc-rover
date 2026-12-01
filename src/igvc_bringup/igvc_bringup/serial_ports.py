"""Find the Arduino Mega serial port for rover_bringup.launch.py.

Order: /dev/ttyMEGA (udev rule in tools/99-igvc-rover.rules), then /dev/serial/by-id entries of an Arduino (USB vendor 2341)
or a CH340 clone (1a86), never a CP2102 (10c4: the RPLiDAR). The by-id names hold the USB vendor only as text
("usb-Arduino__www.arduino.cc__..." / "usb-1a86_USB_Serial-..."), so the vendor ids are read from sysfs when present.
No candidate: /dev/ttyMEGA (the bridge then reports the missing port and respawns).
"""
import os

MEGA_VENDORS = ('2341', '1a86')
LIDAR_VENDORS = ('10c4',)
DEFAULT_PORT = '/dev/ttyMEGA'


def _usb_vendor(dev_path, sys_root='/sys/class/tty'):
    """USB vendor id (hex text) of a tty device, or None. Walks up sysfs from the tty to the USB device."""
    name = os.path.basename(os.path.realpath(dev_path))
    d = os.path.realpath(os.path.join(sys_root, name, 'device'))
    for _ in range(6):
        f = os.path.join(d, 'idVendor')
        if os.path.isfile(f):
            try:
                with open(f) as fh:
                    return fh.read().strip().lower()
            except OSError:
                return None
        parent = os.path.dirname(d)
        if parent == d:
            break
        d = parent
    return None


def _vendor_from_name(name):
    n = name.lower()
    if 'arduino' in n or '2341' in n:
        return '2341'
    if '1a86' in n or 'ch340' in n or 'ch341' in n:
        return '1a86'
    if '10c4' in n or 'cp210' in n or 'silicon_labs' in n:
        return '10c4'
    return None


def find_mega_port(by_id_dir='/dev/serial/by-id', alias=DEFAULT_PORT, sys_root='/sys/class/tty'):
    if os.path.exists(alias):
        return alias
    try:
        names = sorted(os.listdir(by_id_dir))
    except OSError:
        return alias
    for name in names:
        path = os.path.join(by_id_dir, name)
        vendor = _usb_vendor(path, sys_root) or _vendor_from_name(name)
        if vendor in MEGA_VENDORS:
            return path
    return alias
