"""Tk event-loop responsiveness with the REAL adapter thread (isolated ROS domain, no Nav2).

Skipped without a display or rclpy. Checks that commands and ROS work never block Tk, that a
missing navigation server is reported as UNAVAILABLE, and that an unknown destination reaches
the GUI's error callback on the Tk thread.
"""
import os
from pathlib import Path
import sys
import threading
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
CONFIG = Path(__file__).resolve().parents[1] / 'config/destinations.yaml'


def test_tk_loop_stays_responsive_with_real_adapter():
    if not os.environ.get('DISPLAY'):
        pytest.skip('no display')
    pytest.importorskip('rclpy')
    tk = pytest.importorskip('tkinter')
    os.environ['ROS_DOMAIN_ID'] = '79'  # isolated: no Nav2 server exists here
    from team13_mission_control.tk_bridge import MODE_ROS, MODE_STANDALONE, TkMissionBridge
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('display not usable')
    root.withdraw()
    ticks, events, errors, statuses = [], [], [], []
    tk_thread = threading.get_ident()
    callback_threads = set()

    def on_error(message):
        callback_threads.add(threading.get_ident())
        errors.append(message)

    bridge = TkMissionBridge(root, on_status=statuses.append, on_event=events.append, on_error=on_error,
                             destinations_file=CONFIG)
    assert bridge.mode_label == MODE_STANDALONE
    bridge.go_to('North Room')  # not connected -> error, nothing sent
    assert errors and 'standalone' in errors[0]

    def tick():
        ticks.append(time.monotonic())
        root.after(20, tick)
    root.after(0, tick)
    root.after(50, bridge.connect)
    root.after(600, lambda: bridge.go_to('North Room'))
    root.after(700, lambda: bridge.go_to('Kitchen'))
    root.after(3500, root.quit)
    root.mainloop()
    assert bridge.mode_label == MODE_ROS
    bridge.disconnect()
    root.destroy()
    gaps = [b - a for a, b in zip(ticks, ticks[1:])]
    assert max(gaps) < 0.25, f'Tk loop blocked for {max(gaps):.3f} s'
    assert any(e.get('state') == 'UNAVAILABLE' for e in events), events
    assert any('Unknown destination "Kitchen"' in m for m in errors), errors
    assert callback_threads == {tk_thread}
    assert statuses and statuses[-1]['connected'] is False
