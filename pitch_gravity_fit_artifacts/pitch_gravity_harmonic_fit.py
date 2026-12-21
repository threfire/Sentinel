from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


angle = np.array([
    0.974, 0.986, 1.004, 1.022, 1.038, 1.054, 1.075, 1.090, 1.107,
    1.124, 1.142, 1.159, 1.176, 1.194, 1.212, 1.229, 1.245, 1.264,
    1.280, 1.297, 1.315, 1.332, 1.349, 1.367, 1.385, 1.400, 1.416,
    1.437, 1.453, 1.468, 1.488, 1.504, 1.521, 1.556, 1.573, 1.591,
    1.608, 1.626, 1.641, 1.661, 1.677, 1.692, 1.712,
])
torque = np.array([
    -0.970, -0.824, -0.806, -0.834, -0.843, -0.856, -0.910, -0.890,
    -0.934, -0.905, -0.918, -0.955, -0.939, -0.949, -1.020, -0.980,
    -0.969, -1.029, -0.979, -0.973, -1.007, -0.961, -0.962, -0.958,
    -0.966, -0.971, -0.922, -0.963, -0.957, -0.914, -0.938, -0.944,
    -0.914, -0.937, -0.900, -0.859, -0.886, -0.910, -0.814, -0.866,
    -0.857, -0.818, -0.772,
])

# tau(theta) = A*cos(theta) + B*sin(theta) = F*cos(theta - phase)
design = np.column_stack((np.cos(angle), np.sin(angle), np.ones_like(angle)))
a, b = np.linalg.lstsq(design[:, :2], torque, rcond=None)[0]
fit = design[:, :2] @ np.array([a, b])
residual = torque - fit
r = float(np.corrcoef(torque, fit)[0, 1])
r2 = float(1 - np.sum(residual**2) / np.sum((torque - torque.mean())**2))
rmse = float(np.sqrt(np.mean(residual**2)))
mae = float(np.mean(np.abs(residual)))
amplitude = float(np.hypot(a, b))
phase = float(np.arctan2(b, a))
peak_angle = (phase + np.pi) % (2 * np.pi) - np.pi

grid = np.linspace(angle.min(), angle.max(), 600)
grid_fit = a * np.cos(grid) + b * np.sin(grid)

font_manager.fontManager.addfont(r"C:\Windows\Fonts\msyh.ttc")
plt.rcParams["font.family"] = "Microsoft YaHei"
fig, ax = plt.subplots(figsize=(10.5, 6.2), constrained_layout=True)
ax.plot(grid, grid_fit, color="#1769aa", linewidth=2.6,
        label="正弦加余弦最小二乘拟合")
ax.scatter(angle, torque, color="#d1495b", edgecolor="white", linewidth=0.55,
           s=38, zorder=3, label="标定查表数据（运行时力矩）")
ax.set_title("Pitch 重力补偿查表数据的连续曲线拟合")
ax.set_xlabel("统一 pitch 角度（rad）")
ax.set_ylabel("运行时前馈力矩（N·m）")
ax.grid(True, alpha=0.28)
ax.legend(loc="best")
stats = (f"tau = {a:.3f} cos(theta) + {b:.3f} sin(theta)\n"
         f"R2 = {r2:.3f}, correlation = {r:.3f}\n"
         f"RMSE = {rmse:.3f} Nm, MAE = {mae:.3f} Nm")
ax.text(0.02, 0.04, stats, transform=ax.transAxes, va="bottom", ha="left",
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "white", "alpha": 0.92,
              "edgecolor": "#bbbbbb"})
out = Path(__file__).with_name("pitch_gravity_harmonic_fit.png")
fig.savefig(out, dpi=180)
print(f"chart={out}")
print(f"A_cos={a:.9f} Nm")
print(f"B_sin={b:.9f} Nm")
print(f"amplitude={amplitude:.9f} Nm")
print(f"phase_rad={phase:.9f}")
print(f"peak_angle_rad={peak_angle:.9f}")
print(f"pearson_r={r:.9f}")
print(f"r_squared={r2:.9f}")
print(f"rmse_nm={rmse:.9f}")
print(f"mae_nm={mae:.9f}")
print(f"max_abs_residual_nm={np.max(np.abs(residual)):.9f}")
