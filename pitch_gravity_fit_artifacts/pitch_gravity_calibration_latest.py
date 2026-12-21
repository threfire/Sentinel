from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np


data = np.array([
    [0.9962447286, -0.5888344646], [1.0226260424, -0.6181496382],
    [1.0315581560, -0.6450603604], [1.0392330885, -0.6028728485],
    [1.0486255884, -0.6249849200], [1.0567462444, -0.6245067119],
    [1.0746575594, -0.6588467360], [1.0826997757, -0.6826802492],
    [1.0920283794, -0.6407568455], [1.1011153459, -0.6740569472],
    [1.1086542606, -0.6853247881], [1.1269801855, -0.6704190373],
    [1.1445428133, -0.6662300825], [1.1534838676, -0.7012578249],
    [1.1610829830, -0.7023293972], [1.1701188087, -0.6790875196],
    [1.1791645288, -0.6964521408], [1.1878054142, -0.7113523483],
    [1.1962423325, -0.6986082792], [1.2054514885, -0.7355955839],
    [1.2140789032, -0.7632350326], [1.2222764492, -0.7091844678],
    [1.2315887213, -0.7256143093], [1.2578554153, -0.7541155815],
    [1.2654712200, -0.7620201111], [1.2840436697, -0.7388443351],
    [1.2918406725, -0.7433980703], [1.3009979725, -0.6973196268],
    [1.3101420403, -0.7240440845], [1.3186033964, -0.7177363038],
    [1.3269189596, -0.6848914623], [1.3361997604, -0.720859169960],
    [1.3438937664, -0.7292259336], [1.3626095057, -0.6922576427],
    [1.3707878590, -0.7058821917], [1.3890227079, -0.7216244936],
    [1.3964029551, -0.7325211167], [1.4055857658, -0.6634348631],
    [1.4146182537, -0.6844239235], [1.4316231012, -0.6792122722],
    [1.4406471252, -0.7130517960], [1.4484330416, -0.7231206894],
    [1.4579334259, -0.6636025906], [1.4669268131, -0.6853258610],
    [1.4746341705, -0.6910230517], [1.4838783741, -0.6766239405],
    [1.4929606915, -0.6976428628], [1.5011812449, -0.7168621421],
    [1.5095143318, -0.6543415785], [1.5189406872, -0.6576893330],
    [1.5266984701, -0.6734908819], [1.5458447933, -0.6807695627],
    [1.5533982515, -0.6941006184], [1.5714993477, -0.6647351980],
    [1.5794920921, -0.6673643589], [1.5883724689, -0.6134568453],
    [1.5975869894, -0.6383201480], [1.6055877209, -0.6526489258],
    [1.6144125462, -0.6234666705], [1.6243171692, -0.6609610319],
    [1.6320586205, -0.6378521919], [1.6408050060, -0.5840916634],
    [1.6494572163, -0.6013733149], [1.6582794189, -0.6241899133],
    [1.6665697098, -0.5881184936], [1.6758209467, -0.5981293321],
    [1.6849327087, -0.6261518598], [1.6926971674, -0.5442841053],
])
angle, torque = data[:, 0], data[:, 1]
design = np.column_stack((np.cos(angle), np.sin(angle), np.ones_like(angle)))
a, b, c = np.linalg.lstsq(design, torque, rcond=None)[0]
fit_at_points = design @ np.array([a, b, c])
residual = torque - fit_at_points
r = float(np.corrcoef(torque, fit_at_points)[0, 1])
r2 = float(1 - np.sum(residual**2) / np.sum((torque - torque.mean())**2))
rmse = float(np.sqrt(np.mean(residual**2)))
mae = float(np.mean(np.abs(residual)))
grid = np.linspace(angle.min(), angle.max(), 600)
grid_fit = a * np.cos(grid) + b * np.sin(grid) + c
spacing = np.diff(angle)

font_manager.fontManager.addfont(r"C:\Windows\Fonts\msyh.ttc")
plt.rcParams["font.family"] = "Microsoft YaHei"
fig, ax = plt.subplots(figsize=(10.5, 6.2), constrained_layout=True)
ax.plot(grid, grid_fit, color="#1769aa", linewidth=2.6,
        label="拟合曲线 τ=A cosθ+B sinθ+C")
ax.plot(angle, torque, color="#d1495b", linewidth=1.0, alpha=0.55)
ax.scatter(angle, torque, color="#d1495b", edgecolor="white", linewidth=0.5,
           s=35, zorder=3, label="标定查表值（68 点）")
ax.set_title("Pitch 重力补偿最新标定曲线")
ax.set_xlabel("统一 pitch 角度（rad）")
ax.set_ylabel("查表力矩（N·m）")
ax.grid(True, alpha=0.28)
ax.legend(loc="best")
stats = (f"A={a:.3f}, B={b:.3f}, C={c:.3f} N·m\n"
         f"R²={r2:.3f}, r={r:.3f}, RMSE={rmse:.3f} N·m\n"
         f"间隔中位数={np.median(spacing):.4f} rad")
ax.text(0.02, 0.04, stats, transform=ax.transAxes, va="bottom", ha="left",
        bbox={"boxstyle": "round,pad=0.45", "facecolor": "white", "alpha": 0.92,
              "edgecolor": "#bbbbbb"})
out = Path(__file__).with_name("pitch_gravity_calibration_latest.png")
fig.savefig(out, dpi=180)
csv_out = Path(__file__).with_name("pitch_gravity_calibration_latest.csv")
np.savetxt(csv_out, data, delimiter=",", header="pitch_angle_rad,torque_nm", comments="")
print(f"chart={out}")
print(f"csv={csv_out}")
print(f"count={len(angle)}")
print(f"angle_range_rad=({angle.min():.9f}, {angle.max():.9f})")
print(f"spacing_median_rad={np.median(spacing):.9f}")
print(f"spacing_max_rad={np.max(spacing):.9f}")
print(f"A_cos={a:.9f} Nm")
print(f"B_sin={b:.9f} Nm")
print(f"C={c:.9f} Nm")
print(f"pearson_r={r:.9f}")
print(f"r_squared={r2:.9f}")
print(f"rmse_nm={rmse:.9f}")
print(f"mae_nm={mae:.9f}")
print(f"max_abs_residual_nm={np.max(np.abs(residual)):.9f}")
