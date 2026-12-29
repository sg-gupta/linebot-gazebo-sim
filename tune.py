#!/usr/bin/env python3
"""Live tuning window: sliders for speed, Kp and Kd plus an Apply button.
 
Speed is the cruising speed in m/s. It is applied by scaling the node's
max_speed (m/s at PWM 255), so base_pwm and every PWM-based turn offset stay
exactly as tuned: only the real-world speed changes.
"""
import queue
import threading
import tkinter as tk
 
import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
 
TARGET = "/line_follower"
# slider: (label, min, max, step)
SPEED = ("speed (m/s)", 0.05, 0.40, 0.01)
KP = ("Kp", 0.0, 3.0, 0.05)
KD = ("Kd", 0.0, 6.0, 0.1)
NAMES = ["base_pwm", "max_speed", "kp", "kd"]
 
 
def dbl(name, value):
    return Parameter(name=name, value=ParameterValue(
        type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))
 
 
def main():
    rclpy.init()
    node = rclpy.create_node("tune_gui")
    get_cli = node.create_client(GetParameters, f"{TARGET}/get_parameters")
    set_cli = node.create_client(SetParameters, f"{TARGET}/set_parameters")
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
 
    events = queue.Queue()   # worker threads -> Tk thread
 
    root = tk.Tk()
    root.title("Tune")
    root.attributes("-topmost", True)
    root.geometry("+60+60")
 
    status = tk.StringVar(value="waiting for line_follower...")
    speed, kp, kd = tk.DoubleVar(value=0.17), tk.DoubleVar(value=0.8), tk.DoubleVar(value=2.2)
    for (label, lo, hi, step), var in ((SPEED, speed), (KP, kp), (KD, kd)):
        tk.Scale(root, from_=lo, to=hi, resolution=step, orient="horizontal",
                 label=label, variable=var, length=260).pack(padx=12, pady=(6, 0))
 
    def read_params(then):
        """Ask the node for its current values, then call then(dict)."""
        req = GetParameters.Request()
        req.names = NAMES
        fut = get_cli.call_async(req)
        fut.add_done_callback(lambda f: then(dict(
            zip(NAMES, (v.double_value for v in f.result().values)))))
 
    def load_current():
        if not get_cli.wait_for_service(timeout_sec=15.0):
            events.put(("status", "line_follower not found"))
            return
        read_params(lambda p: events.put(("init", p)))
 
    def apply_values():
        if not (get_cli.service_is_ready() and set_cli.service_is_ready()):
            events.put(("status", "line_follower not running"))
            return
        want_speed, want_kp, want_kd = speed.get(), kp.get(), kd.get()
 
        def send(p):
            # cruise speed = base_pwm / 255 * max_speed  ->  solve for max_speed
            max_speed = want_speed * 255.0 / max(p["base_pwm"], 1.0)
            req = SetParameters.Request()
            req.parameters = [dbl("max_speed", max_speed), dbl("kp", want_kp), dbl("kd", want_kd)]
            text = f"speed {want_speed:.2f} m/s  kp {want_kp:g}  kd {want_kd:g}"
            fut = set_cli.call_async(req)
            fut.add_done_callback(lambda f: events.put(("status", (
                "applied: " if all(r.successful for r in f.result().results)
                else "rejected: ") + text)))
 
        read_params(send)    # read base_pwm fresh, so a changed base_pwm is respected
 
    def poll():
        while not events.empty():
            kind, data = events.get()
            if kind == "status":
                status.set(data)
            else:   # "init": show what the node is running now
                speed.set(round(data["base_pwm"] / 255.0 * data["max_speed"], 2))
                kp.set(data["kp"])
                kd.set(data["kd"])
                status.set("loaded current values")
        root.after(100, poll)
 
    tk.Button(root, text="APPLY  (Enter)", font=("Sans", 14),
              command=apply_values, padx=20, pady=8).pack(padx=12, pady=(12, 4))
    tk.Label(root, textvariable=status).pack(pady=(2, 10))
    root.bind("<Return>", lambda e: apply_values())
 
    threading.Thread(target=load_current, daemon=True).start()
    poll()
    try:
        root.mainloop()
    finally:
        rclpy.try_shutdown()
 
 
main()
 