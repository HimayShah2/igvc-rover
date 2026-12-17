"""serial_bridge_node.port_holders: a port another process holds is detected (the bridge then refuses to open it, no Mega reset)."""
import os
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_control'))
from igvc_control.serial_bridge_node import port_holders  # noqa: E402


def test_other_process_holding_the_file_is_found_and_released():
    with tempfile.NamedTemporaryFile() as f:
        assert port_holders(f.name) == []                          # only this process has it open: ignored
        p = subprocess.Popen([sys.executable, '-c', 'import sys,time; h=open(sys.argv[1]); time.sleep(5)', f.name])
        try:
            for _ in range(50):
                if port_holders(f.name):
                    break
                time.sleep(0.05)
            assert port_holders(f.name) == [p.pid]
        finally:
            p.kill(); p.wait()
        assert port_holders(f.name) == []


def test_missing_port_is_never_busy():
    assert port_holders('/dev/does_not_exist_igvc') == []
