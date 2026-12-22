#!/usr/bin/env python3

import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
from pathlib import Path

#  Path to CSV files
HERE = Path(__file__).resolve().parent
CSV_FILE = HERE / "11sec_motion_0.csv"        # CSV file name
OUT_PNG  = HERE / "gyro_rotation_deg.png"     # Output image

# Load CSV
df = pd.read_csv(CSV_FILE)

# Time 
if "ros_t" in df.columns:
    t = df["ros_t"].to_numpy()
elif "bag_t" in df.columns:
    t = df["bag_t"].to_numpy()
else:
    t = np.arange(len(df)) / 40.0  # assume 40 Hz fallback if none found
t = t - t[0]  # start time at zero

# Gyro (rad/s to deg/s)
rad2deg = 180.0 / np.pi
# This CSV was recorded with a driver that multiplied the VN-100 gyro output
# (already in rad/s) by pi/180, so undo that first.
driver_fix = 180.0 / np.pi
gx = df["gyro_x"].to_numpy() * driver_fix * rad2deg
gy = df["gyro_y"].to_numpy() * driver_fix * rad2deg
gz = df["gyro_z"].to_numpy() * driver_fix * rad2deg

# Plot
plt.figure(figsize=(10,6))
plt.plot(t, gx, 'r-', marker='o', markevery=30, label='Gyro X (deg/s)')
plt.plot(t, gy, 'g-', marker='x', markevery=30, label='Gyro Y (deg/s)')
plt.plot(t, gz, 'b-', marker='s', markevery=30, label='Gyro Z (deg/s)')

plt.title("Rotational Rate from Gyroscope (deg/s)")
plt.xlabel("Time (s)")
plt.ylabel("Angular Rate (deg/s)")
plt.grid(True, alpha=0.4)
plt.legend()
plt.tight_layout()

# Save to folder
out_path = Path(OUT_PNG)
plt.savefig(out_path, dpi=300)
print(f"Saved plot: {out_path}")

plt.close()
