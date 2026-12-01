"""igvc_bringup.serial_ports.find_mega_port: /dev/ttyMEGA first, then an Arduino or CH340 in by-id, never the CP2102 RPLiDAR."""
import importlib.util
import os

_SPEC = importlib.util.spec_from_file_location(
    'serial_ports', os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_bringup', 'igvc_bringup', 'serial_ports.py'))
sp = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(sp)


def _by_id(tmp_path, names):
    d = tmp_path / 'by-id'
    d.mkdir()
    for n in names:
        (d / n).write_text('')
    return str(d)


def test_alias_wins(tmp_path):
    alias = tmp_path / 'ttyMEGA'
    alias.write_text('')
    d = _by_id(tmp_path, ['usb-Arduino__www.arduino.cc__0042_X-if00'])
    assert sp.find_mega_port(d, str(alias), str(tmp_path / 'sys')) == str(alias)


def test_lidar_is_never_chosen(tmp_path):
    d = _by_id(tmp_path, ['usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_abc-if00-port0'])
    assert sp.find_mega_port(d, '/nonexistent/ttyMEGA', str(tmp_path / 'sys')) == '/nonexistent/ttyMEGA'


def test_arduino_and_ch340_found(tmp_path):
    d = _by_id(tmp_path, ['usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_abc-if00-port0',
                          'usb-Arduino__www.arduino.cc__0042_X-if00'])
    assert sp.find_mega_port(d, '/nonexistent/ttyMEGA', str(tmp_path / 'sys')).endswith('Arduino__www.arduino.cc__0042_X-if00')
    d2 = tmp_path / 'b2'; d2.mkdir(); (d2 / 'usb-1a86_USB_Serial-if00-port0').write_text('')
    assert sp.find_mega_port(str(d2), '/nonexistent/ttyMEGA', str(tmp_path / 'sys')).endswith('usb-1a86_USB_Serial-if00-port0')


def test_sysfs_vendor_overrides_name(tmp_path):
    # tty name says nothing; sysfs says 10c4 -> rejected
    sysr = tmp_path / 'sys'; dev = sysr / 'ttyUSB0' / 'device'; dev.mkdir(parents=True)
    (sysr / 'ttyUSB0' / 'idVendor').write_text('10c4\n')
    d = tmp_path / 'b'; d.mkdir()
    os.symlink(str(tmp_path / 'ttyUSB0'), str(d / 'usb-Generic_Serial-if00'))
    assert sp.find_mega_port(str(d), '/nonexistent/ttyMEGA', str(sysr)) == '/nonexistent/ttyMEGA'


def test_missing_by_id_dir(tmp_path):
    assert sp.find_mega_port(str(tmp_path / 'none'), '/nonexistent/ttyMEGA') == '/nonexistent/ttyMEGA'
