from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


angles = np.array([
    0.974, 0.986, 1.004, 1.022, 1.038, 1.054, 1.075, 1.090, 1.107,
    1.124, 1.142, 1.159, 1.176, 1.194, 1.212, 1.229, 1.245, 1.264,
    1.280, 1.297, 1.315, 1.332, 1.349, 1.367, 1.385, 1.400, 1.416,
    1.437, 1.453, 1.468, 1.488, 1.504, 1.521, 1.556, 1.573, 1.591,
    1.608, 1.626, 1.641, 1.661, 1.677, 1.692, 1.712,
])
table_torque = np.array([
    -0.970, -0.824, -0.806, -0.834, -0.843, -0.856, -0.910, -0.890,
    -0.934, -0.905, -0.918, -0.955, -0.939, -0.949, -1.020, -0.980,
    -0.969, -1.029, -0.979, -0.973, -1.007, -0.961, -0.962, -0.958,
    -0.966, -0.971, -0.922, -0.963, -0.957, -0.914, -0.938, -0.944,
    -0.914, -0.937, -0.900, -0.859, -0.886, -0.910, -0.814, -0.866,
    -0.857, -0.818, -0.772,
]) * 0.72

# Legacy model parameters: 1.5 kg, 0.04 m forward, 0.02 m upward.
mass_kg = 1.5
gravity = 9.80665
com_forward_m = 0.04
com_up_m = 0.02
runtime_scale = 0.72

def old_model(theta):
    return (-mass_kg * gravity *
            (com_forward_m * np.cos(theta) + com_up_m * np.sin(theta)) *
            runtime_scale)


model_at_samples = old_model(angles)
pearson_r = float(np.corrcoef(table_torque, model_at_samples)[0, 1])
rmse = float(np.sqrt(np.mean((table_torque - model_at_samples) ** 2)))
mae = float(np.mean(np.abs(table_torque - model_at_samples)))
bias = float(np.mean(table_torque - model_at_samples))

curve_angles = np.linspace(angles.min(), angles.max(), 500)
curve_torque = old_model(curve_angles)

font_manager.fontManager.addfont(r"C:\Windows\Fonts\msyh.ttc")
plt.rcParams.update({
    "font.family": "Microsoft YaHei",
    "font.size": 11,
    "axes.titlesize": 14,
    "axes.labelsize": 11,
})
fig, ax = plt.subplots(figsize=(10.5, 6.2), constrained_layout=True)
ax.plot(curve_angles, curve_torque, color="#1769aa", linewidth=2.4,
        label="旧参数模型输出（含 0.72）")
ax.plot(angles, table_torque, color="#d1495b", linewidth=1.3, alpha=0.8)
ax.scatter(angles, table_torque, color="#d1495b", edgecolor="white", linewidth=0.5,
           s=38, zorder=3, label="标定查表输出（43 点，含 0.72）")
ax.set_title("Pitch 重力补偿力矩曲线对比")
ax.set_xlabel("统一 pitch 角度（rad）")
ax.set_ylabel("运行时前馈力矩（N·m）")
ax.grid(True, alpha=0.28)
ax.legend(loc="best", frameon=True)
summary = (f"Pearson r = {pearson_r:.3f}\n"
           f"RMSE = {rmse:.3f} N·m\n"
           f"平均差 = {bias:.3f} N·m")
ax.text(0.02, 0.04, summary, transform=ax.transAxes, va="bottom", ha="left",
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "white", "alpha": 0.9,
              "edgecolor": "#bbbbbb"})

out = Path(__file__).with_name("pitch_gravity_curve_comparison.png")
fig.savefig(out, dpi=180)
print(f"chart={out}")
print(f"pearson_r={pearson_r:.6f}")
print(f"rmse_nm={rmse:.6f}")
print(f"mae_nm={mae:.6f}")
print(f"mean_table_minus_model_nm={bias:.6f}")
print(f"table_range_nm=({table_torque.min():.6f}, {table_torque.max():.6f})")
print(f"model_range_nm=({model_at_samples.min():.6f}, {model_at_samples.max():.6f})")
