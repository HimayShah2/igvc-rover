#!/usr/bin/env python3
"""E-stop round trip: /estop (software latch) -> serial_bridge_node -> Mega -> /encoder_state.estop.

Run with the wheels OFF the ground. serial_bridge_node must be running with the Mega connected.
Steps: publish /estop False (clear), check the flag is False; publish True, check it becomes True within --timeout s;
publish False, check it clears. The script ends with /estop False.
If the hardware E-stop switch (Mega pin 30) is pressed, the Mega stays latched and the clear step FAILS: that is correct.
Exit codes: 0 = round trip works, 1 = the flag did not follow, 2 = inconclusive (no /encoder_state, rclpy cannot start).
ASSUMED: the Mega reports its latch state in EncoderState.estop (message field comment: "True = E-STOP triggered").
"""
import argparse
import sys
import time


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--timeout', type=float, default=3.0, help='seconds to wait for each state change (default 3)')
    try:
        args = ap.parse_args(argv)
    except SystemExit as e:
        return 0 if e.code == 0 else 2
    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import Bool
        from igvc_msgs.msg import EncoderState
        rclpy.init()
    except Exception as e:  # noqa: BLE001
        print(f'inconclusive: cannot start rclpy or import igvc_msgs (source install/setup.bash?): {e}')
        return 2

    node = Node('check_estop')
    pub = node.create_publisher(Bool, '/estop', 10)
    state = {'estop': None, 'n': 0}

    def on_enc(m):
        state['estop'] = bool(m.estop)
        state['n'] += 1

    node.create_subscription(EncoderState, '/encoder_state', on_enc, 10)

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def drive(value):
        """Publish `value` at 5 Hz until /encoder_state.estop equals it, or timeout. Return True on success."""
        end = time.monotonic() + args.timeout
        while time.monotonic() < end:
            pub.publish(Bool(data=value))
            spin(0.2)
            if state['estop'] is value:
                return True
        return False

    try:
        spin(1.5)
        if state['n'] == 0:
            print('inconclusive: no /encoder_state messages. Is serial_bridge_node running and the Mega connected?')
            return 2
        if node.count_subscribers('/estop') == 0:
            print('inconclusive: nobody subscribes to /estop (serial_bridge_node not running?)')
            return 2
        if not drive(False):
            print('FAIL  initial clear: /encoder_state.estop stays True (hardware E-stop pressed or open circuit on pin 30?)')
            return 1
        print('PASS  start state: estop False')
        if not drive(True):
            print(f'FAIL  latch: /encoder_state.estop did not become True within {args.timeout:.1f} s')
            drive(False)
            return 1
        print('PASS  latch: estop True')
        if not drive(False):
            print(f'FAIL  clear: /encoder_state.estop did not become False within {args.timeout:.1f} s')
            return 1
        print('PASS  clear: estop False')
        return 0
    finally:
        try:
            pub.publish(Bool(data=False))
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
