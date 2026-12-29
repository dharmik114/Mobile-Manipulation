#!/usr/bin/env python3
"""Task manager GUI: buttons to fetch the red / green / blue cube, CANCEL (stop + return to
start) and E-STOP (hold everything, release to resume). Talks to bt_runner:
  action  /fetch_cube           (mobman_behaviourtree/action/FetchCube)
  service /bt_runner/estop      (std_srvs/SetBool)"""
import queue
import os
import signal
import threading
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import SetBool

from mobman_behaviourtree.action import FetchCube

CANCELED, SUCCEEDED, ABORTED = 5, 4, 6   # action_msgs/GoalStatus


class RosSide(Node):
    def __init__(self, events):
        super().__init__('task_manager_gui')
        self.ev = events
        self.client = ActionClient(self, FetchCube, 'fetch_cube')
        self.estop_cli = self.create_client(SetBool, '/bt_runner/estop')
        self.cancel_cli = self.create_client(SetBool, '/bt_runner/cancel')
        self.goal_handle = None

    def fetch(self, color):
        if not self.client.wait_for_server(timeout_sec=1.0):
            self.ev.put(('log', 'fetch_cube server not available (is bt_runner running?)'))
            self.ev.put(('idle',)); return
        fut = self.client.send_goal_async(FetchCube.Goal(color=color), feedback_callback=self._fb)
        fut.add_done_callback(self._accepted)

    def _fb(self, msg):
        self.ev.put(('step', msg.feedback.current_step))

    def _accepted(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.ev.put(('log', 'Goal rejected (task already running or unknown colour)'))
            self.ev.put(('idle',)); return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(self._done)

    def _done(self, fut):
        r = fut.result()
        self.goal_handle = None
        self.ev.put(('result', r.status, r.result.success, r.result.message))

    def cancel(self):
        requested = False
        if self.cancel_cli.wait_for_service(timeout_sec=1.0):
            self.cancel_cli.call_async(SetBool.Request(data=True))
            requested = True
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            requested = True
        self.ev.put(('log', 'Cancel requested: stopping and returning to start...'
                     if requested else 'Cancel failed: bt_runner is not available'))

    def power_off(self):
        self.ev.put(('log', 'Powering off: stopping the launch system...'))
        # The GUI is a child of ros2 launch.  SIGINT to its parent is the same
        # shutdown path as Ctrl+C in the launch terminal.
        try:
            os.kill(os.getppid(), signal.SIGINT)
        finally:
            rclpy.shutdown()

    def estop(self, engage):
        if not self.estop_cli.wait_for_service(timeout_sec=1.0):
            self.ev.put(('log', 'E-stop service not available')); return False
        self.estop_cli.call_async(SetBool.Request(data=engage))
        return True


class App:
    def __init__(self, root, ros):
        self.root, self.ros = root, ros
        self.running, self.estopped = False, False
        root.title('Mobile Manipulator - Task Manager')
        root.geometry('560x600')
        root.configure(bg='#1F2A44')
        tk.Label(root, text='TASK MANAGER', font=('Helvetica', 18, 'bold'), fg='white', bg='#1F2A44').pack(pady=(14, 2))
        tk.Label(root, text='Select the cube the robot should fetch', fg='#9AA8BA', bg='#1F2A44').pack()

        fr = tk.Frame(root, bg='#1F2A44'); fr.pack(pady=12)
        self.cbtn = {}
        for name, col in (('red', '#C0392B'), ('green', '#2E8B57'), ('blue', '#2F6DB5')):
            b = tk.Button(fr, text=f'FETCH {name.upper()}\nCUBE', width=12, height=3, bg=col, fg='white',
                          activebackground=col, font=('Helvetica', 11, 'bold'), relief='flat',
                          command=lambda n=name: self.start(n))
            b.pack(side='left', padx=8); self.cbtn[name] = b

        fr2 = tk.Frame(root, bg='#1F2A44'); fr2.pack(pady=4)
        self.cancel_b = tk.Button(fr2, text='CANCEL\n(stop and return)', width=18, height=2, bg='#D98E04', fg='white',
                                  font=('Helvetica', 10, 'bold'), relief='flat', state='disabled', command=self.ros.cancel)
        self.cancel_b.pack(side='left', padx=8)
        self.estop_b = tk.Button(fr2, text='E-STOP', width=18, height=2, bg='#B03A48', fg='white',
                                 font=('Helvetica', 10, 'bold'), relief='flat', command=self.toggle_estop)
        self.estop_b.pack(side='left', padx=8)
        self.power_b = tk.Button(fr2, text='POWER OFF', width=18, height=2, bg='#444444', fg='white',
                                 font=('Helvetica', 10, 'bold'), relief='flat', command=self.ros.power_off)
        self.power_b.pack(side='left', padx=8)

        box = tk.Frame(root, bg='#F2F5F8'); box.pack(fill='x', padx=20, pady=12)
        self.status = tk.Label(box, text='IDLE', font=('Helvetica', 14, 'bold'), bg='#F2F5F8', fg='#2E8B57'); self.status.pack(pady=(8, 0))
        self.step = tk.Label(box, text='Waiting for a command', bg='#F2F5F8', fg='#222B38'); self.step.pack()
        self.bar = ttk.Progressbar(box, mode='indeterminate', length=460); self.bar.pack(pady=8, padx=10)

        self.log = tk.Text(root, height=12, bg='#10172A', fg='#D6DEE9', relief='flat', font=('Consolas', 9), state='disabled')
        self.log.pack(fill='both', expand=True, padx=20, pady=(0, 16))
        self.say('Task manager started.')

    def say(self, t):
        self.log.configure(state='normal'); self.log.insert('end', f'[{time.strftime("%H:%M:%S")}] {t}\n')
        self.log.see('end'); self.log.configure(state='disabled')

    def set_running(self, run):
        self.running = run
        for b in self.cbtn.values(): b.configure(state='disabled' if run else 'normal')
        self.cancel_b.configure(state='normal' if run else 'disabled')
        (self.bar.start(12) if run else self.bar.stop())

    def start(self, color):
        if self.running: return
        self.set_running(True)
        self.status.configure(text=f'RUNNING: {color.upper()} CUBE', fg='#0E7C86')
        self.step.configure(text='Starting...'); self.say(f'Command: fetch {color} cube')
        self.ros.fetch(color)

    def toggle_estop(self):
        self.estopped = not self.estopped
        if not self.ros.estop(self.estopped):
            self.estopped = not self.estopped; return
        if self.estopped:
            self.estop_b.configure(text='RELEASE E-STOP', bg='#6E1F2A'); self.status.configure(text='E-STOP ENGAGED', fg='#B03A48')
            self.say('E-STOP engaged: all motion stopped')
        else:
            self.estop_b.configure(text='E-STOP', bg='#B03A48')
            self.status.configure(text='RUNNING' if self.running else 'IDLE', fg='#0E7C86' if self.running else '#2E8B57')
            self.say('E-STOP released: resuming')

    def poll(self, q):
        try:
            while True:
                e = q.get_nowait()
                if e[0] == 'step': self.step.configure(text=e[1]); self.say(e[1])
                elif e[0] == 'log': self.say(e[1])
                elif e[0] == 'idle': self.set_running(False); self.status.configure(text='IDLE', fg='#2E8B57')
                elif e[0] == 'result':
                    _, st, ok, msg = e
                    self.set_running(False)
                    if st == SUCCEEDED and ok: self.status.configure(text='DONE', fg='#2E8B57')
                    elif st == CANCELED: self.status.configure(text='CANCELLED', fg='#D98E04')
                    else: self.status.configure(text='FAILED', fg='#B03A48')
                    self.step.configure(text=msg); self.say(msg)
        except queue.Empty:
            pass
        self.root.after(100, self.poll, q)


def main():
    rclpy.init()
    q = queue.Queue()
    ros = RosSide(q)
    ex = MultiThreadedExecutor(); ex.add_node(ros)
    threading.Thread(target=ex.spin, daemon=True).start()
    root = tk.Tk(); app = App(root, ros); app.poll(q)
    try:
        root.mainloop()
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
