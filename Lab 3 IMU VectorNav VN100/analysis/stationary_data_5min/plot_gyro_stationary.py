#!/usr/bin/env python3
import pandas as pd
import matplotlib.pyplot as plt
import numpy as np
from pathlib import Path

# File paths to CSV files
outdir = Path(__file__).resolve().parent
csv_path = outdir / "stationary_data_5min_0.csv"

# Load CSV data
print(f"Loading CSV: {csv_path}")
df = pd.read_csv(csv_path)
print(f"Loaded {len(df)} rows")

# Time array
if "ros_t" in df.columns:
    t = df["ros_t"].to_numpy() - df["ros_t"].iloc[0]
else:
    dt = 1.0 / 40.0
    t = np.arange(len(df)) * dt

# Setting plot 
gyro_cols = ["gyro_x", "gyro_y", "gyro_z"]
titles = ["Gyro X (rad/s)", "Gyro Y (rad/s)", "Gyro Z (rad/s)"]
# This CSV was recorded with a driver that multiplied the VN-100 gyro output
# (already in rad/s) by pi/180, so undo that before plotting.
driver_fix = 180.0 / np.pi

fig, axes = plt.subplots(1, 3, figsize=(15, 4))
for i, col in enumerate(gyro_cols):
    axes[i].plot(t, df[col] * driver_fix, marker='.', markersize=2, linewidth=1)
    axes[i].set_title(titles[i])
    axes[i].set_xlabel("Time (s)")
    axes[i].set_ylabel("Angular Rate (rad/s)")
    axes[i].grid(alpha=0.3)

# Overall title and save
plt.suptitle("Stationary IMU Gyroscope Data (X, Y, Z)")
plt.tight_layout()
outfile = outdir / "stationary_gyro_xyz.png"
plt.savefig(outfile, dpi=200)
plt.close()
print(f"Saved {outfile}")
