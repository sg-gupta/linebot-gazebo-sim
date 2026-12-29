#!/usr/bin/env python3
import random
import subprocess
import threading
import time
import tkinter as tk

WORLD = "track"
MODEL = "linebot"


def pub(topic, msgtype, msg):
    r = subprocess.run(
        ["gz", "topic", "-t", f"/world/{WORLD}/wrench{topic}",
         "-m", msgtype, "-p", msg],
        capture_output=True, text=True)
    if r.returncode != 0:
        print("gz topic failed:", r.stderr.strip())


def bump(strength, duration):
    tz = strength * random.choice([-1, 1]) * random.uniform(0.7, 1.0)
    msg = (f"entity: {{name: '{MODEL}', type: MODEL}}, "
           f"wrench: {{torque: {{z: {tz:.3f}}}}}")
    pub("/persistent", "gz.msgs.EntityWrench", msg)   # keeps applying every step
    try:
        time.sleep(duration)
    finally:
        # the clear topic takes an Entity, not an EntityWrench
        pub("/clear", "gz.msgs.Entity", f"name: '{MODEL}', type: MODEL")
    return tz

def main():
    root = tk.Tk()
    root.title("Bump")
    root.attributes("-topmost", True)

    status = tk.StringVar(value="ready")
    strength = tk.DoubleVar(value=0.2)
    duration = tk.DoubleVar(value=0.05)

    def on_bump(event=None):
        def run():
            tz = bump(strength.get(), duration.get())
            status.set(f"bumped, torque {tz:+.2f} N.m")
        threading.Thread(target=run, daemon=True).start()

    tk.Button(root, text="BUMP  (space)", font=("Sans", 16),
              command=on_bump, padx=20, pady=12).pack(padx=12, pady=(12, 6))
    tk.Scale(root, from_=0.05, to=2.0, resolution=0.05, orient="horizontal",
             label="strength (N.m)", variable=strength,
             length=240).pack(padx=12)
    tk.Scale(root, from_=0.05, to=0.5, resolution=0.01, orient="horizontal",
             label="duration (s)", variable=duration,
             length=240).pack(padx=12)
    tk.Label(root, textvariable=status).pack(pady=(4, 10))
    root.bind("<space>", on_bump)
    root.mainloop()


main()