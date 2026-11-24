"""Minimal Tk panel for exercising the ROS 2 mission adapter.

This is an ADAPTER TEST HARNESS, not an operator GUI. It shows only values reported
by Nav2. Run:  ros2 run team13_mission_control team13_mission_panel [--hardware]
"""
import argparse
from pathlib import Path
import tkinter as tk
from tkinter import ttk

from . import destinations as destinations_module
from .tk_bridge import TkMissionBridge


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--destinations', type=Path)
    p.add_argument('--event-log', type=Path)
    p.add_argument('--hardware', action='store_true',
                   help='require motion-gate authorization and publish the operator heartbeat')
    a = p.parse_args(argv)
    dset = destinations_module.load(a.destinations)

    root = tk.Tk()
    root.title('Adapter test panel (not the team mission-control GUI)')
    mode = tk.StringVar(value='Not connected')
    fields = {k: tk.StringVar(value='-') for k in
              ('state', 'destination', 'detail', 'remaining', 'eta', 'recoveries', 'pose',
               'server', 'gate')}
    ttk.Label(root, textvariable=mode, foreground='#8a4b00').grid(row=0, column=0, columnspan=4, sticky='w')
    for row, key in enumerate(fields, start=1):
        ttk.Label(root, text=key.capitalize() + ':').grid(row=row, column=0, sticky='e')
        ttk.Label(root, textvariable=fields[key], width=70).grid(row=row, column=1, columnspan=3, sticky='w')
    history = tk.Listbox(root, height=8, width=90)
    history.grid(row=20, column=0, columnspan=4, pady=4)
    note = ttk.Label(root, foreground='#a00000', text='Cancel/Pause are software requests to Nav2, '
                     'NOT an emergency stop. Use the physical E-stop if the robot misbehaves.')
    note.grid(row=21, column=0, columnspan=4, sticky='w')

    def on_status(s):
        fb = s.get('feedback') or {}
        fields['state'].set(s.get('state'))
        fields['destination'].set(s.get('destination') or '-')
        fields['detail'].set((s.get('detail') or '')[:110])
        fields['remaining'].set(f'{fb["distance_remaining_m"]:.2f} m (Nav2)' if fb else '-')
        fields['eta'].set(f'{fb["estimated_time_remaining_s"]:.0f} s (Nav2 estimate)' if fb else '-')
        fields['recoveries'].set(str(fb.get('number_of_recoveries', '-')))
        fields['pose'].set(f'({fb["x"]:.2f}, {fb["y"]:.2f}, {fb["yaw"]:.2f} rad) {fb["frame_id"]}' if fb else '-')
        fields['server'].set('available' if s.get('connected') else 'NOT AVAILABLE')
        gate = s.get('motion_gate')
        fields['gate'].set('no status' if gate is None else
                           f'{"PERMITTED" if gate["motion_permitted"] else "BLOCKED"} — {gate["reason"]}')

    def on_event(e):
        if e.get('kind') == 'state' and e.get('state') in ('SUCCEEDED', 'FAILED', 'CANCELED', 'REJECTED',
                                                            'TIMED_OUT', 'UNAVAILABLE', 'COMM_LOST', 'PAUSED'):
            history.insert(0, f'#{e["mission_id"]} {e.get("destination")}: {e["state"]} — {e.get("detail", "")}')
        elif e.get('kind') == 'command_refused':
            history.insert(0, f'REFUSED {e["command"]}: {e["error"]}')

    bridge = TkMissionBridge(root, on_status=on_status, on_event=on_event,
                             on_error=lambda m: history.insert(0, f'ERROR: {m}'),
                             destinations_file=a.destinations, event_log=a.event_log,
                             require_motion_gate=a.hardware, publish_heartbeat=a.hardware)
    buttons = ttk.Frame(root)
    buttons.grid(row=30, column=0, columnspan=4, pady=6)
    for i, name in enumerate(dset.names()):
        ttk.Button(buttons, text=name, command=lambda n=name: bridge.go_to(n)).grid(row=0, column=i)
    for i, (label, fn) in enumerate([('Cancel', bridge.cancel), ('Pause', bridge.pause),
                                     ('Resume', bridge.resume), ('Return Home', bridge.return_home)]):
        ttk.Button(buttons, text=label, command=fn).grid(row=1, column=i)

    bridge.connect()
    mode.set(bridge.mode_label)

    def close():
        bridge.disconnect()
        root.destroy()
    root.protocol('WM_DELETE_WINDOW', close)
    root.mainloop()


if __name__ == '__main__':
    main()
