"""Read Mid-360 scans in Python: load the plugin, step the example, and turn the sensor data into an N x 3 array.

    python3 examples/scan.py build/libmujoco_livox_mid360.so examples/warehouse.xml
"""

import sys

import mujoco
import numpy as np

plugin, model_path = sys.argv[1], sys.argv[2]
mujoco.mj_loadPluginLibrary(plugin)
model = mujoco.MjModel.from_xml_path(model_path)
data = mujoco.MjData(model)

sensor = model.sensor("mid360")
while data.time < 0.25:
    mujoco.mj_step(model, data)

values = data.sensordata[sensor.adr[0] : sensor.adr[0] + sensor.dim[0]]
scan, t_start, t_end, n = values[:4]
points = values[4:].reshape(-1, 5)[: int(n)]  # x, y, z, dt, geom per point, in the lidar's frame
xyz, dt, geom = points[:, :3], points[:, 3], points[:, 4].astype(int)
print(f"scan {int(scan)} from {t_start:.3f} s to {t_end:.3f} s: {int(n)} points")
print(f"nearest {np.linalg.norm(xyz, axis=1).min():.2f} m, farthest {np.linalg.norm(xyz, axis=1).max():.2f} m")
print("most hit:", model.geom(np.bincount(geom).argmax()).name)
