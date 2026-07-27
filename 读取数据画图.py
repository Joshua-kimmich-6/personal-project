import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
import os
import glob

# ==========================================
# 1. 顶级学术排版设置
# ==========================================
plt.rcParams['font.sans-serif'] = ['SimSun', 'Times New Roman']
plt.rcParams['axes.unicode_minus'] = False

# ==========================================
# 2. 读取真刀真枪跑出来的 CSV 数据
# ==========================================
try:
    # 查找当前文件夹下所有以 .csv 结尾的文件
    csv_files = glob.glob('*3D*.csv') + glob.glob('AUV_Lattice_Data_*.csv')

    if not csv_files:
        raise FileNotFoundError(">> [致命错误] 当前文件夹下没有找到任何 CSV 文件，请先运行仿真！")

    # 核心魔法：根据文件的修改时间 (getmtime) 找到最新生成的那一个
    latest_csv = max(csv_files, key=os.path.getmtime)

    print(f">> [数据加载成功] 自动锁定最新仿真数据：{latest_csv}")

    # 读取最新的数据
    df = pd.read_csv(latest_csv)
    print(">> 成功读取 CSV 数据！共包含 {} 步真实轨迹。".format(len(df)))

except FileNotFoundError as e:
    print(f">> [错误] {e}")
    exit()
except Exception as e:
    print(f">> [未知错误] 读取数据时出错: {e}")
    exit()

# ==========================================
# 3. 构建 3D 验尸现场
# ==========================================
fig = plt.figure(figsize=(14, 10))
ax = fig.add_subplot(111, projection='3d')

# 画半透明冰盖
X_surf, Y_surf = np.meshgrid(np.linspace(0, 1000, 20), np.linspace(0, 1000, 20))
ax.plot_surface(X_surf, Y_surf, np.zeros_like(X_surf), color='#F9E79F', alpha=0.2)

# 重建深水冰山
icebergs = [
    {'x': 300, 'y': 400, 'r': 140},  # 左侧冰山
    {'x': 600, 'y': 550, 'r': 150},  # 右侧冰山 (与左侧形成 45 米宽的缝隙)
    {'x': 350, 'y': 800, 'r': 130}   # 顶部冰山 (与右侧形成 73 米宽的缝隙)
]

def draw_cylinder(x, y, r, d=180):
    z = np.linspace(0, -d, 50)
    theta = np.linspace(0, 2*np.pi, 50)
    theta_grid, z_grid = np.meshgrid(theta, z)
    x_grid = r * np.cos(theta_grid) + x
    y_grid = r * np.sin(theta_grid) + y
    norm = plt.Normalize(vmin=-180, vmax=0)
    colors = plt.cm.Blues_r(norm(z_grid))
    ax.plot_surface(x_grid, y_grid, z_grid, facecolors=colors, alpha=0.5, linewidth=0)

for ib in icebergs:
    draw_cylinder(ib['x'], ib['y'], ib['r'])

# ==========================================
import matplotlib.colors as mcolors

# ==========================================
# 4. 绘制 CSV 真实轨迹与姿态箭头 (热力学升级版)
# ==========================================
# 画轨迹底线
ax.plot(df['X'], df['Y'], df['Z'], color='gray', linewidth=2, alpha=0.4, label='MPC 实际轨迹')

# 建立连续热力色带 (5米为极危红，30米以上为绝对安全绿)
norm = mcolors.Normalize(vmin=5, vmax=30)
cmap = plt.cm.RdYlGn # 经典的 红-黄-绿 连续色带

step_render = 2 # 稍微画密一点，视觉冲击力更强
for i in range(0, len(df), step_render):
    px, py, pz = df['X'].iloc[i], df['Y'].iloc[i], df['Z'].iloc[i]

    yaw_rad = np.radians(df['Yaw_deg'].iloc[i])
    pitch_rad = np.radians(df['Pitch_deg'].iloc[i])

    dx = np.cos(yaw_rad) * np.cos(pitch_rad)
    dy = np.sin(yaw_rad) * np.cos(pitch_rad)
    dz = np.sin(pitch_rad)

    # 【核心改动】：直接读取真实间距，映射热力颜色！
    clearance = df['Clearance_Iceberg'].iloc[i]
    arrow_color = cmap(norm(clearance))

    ax.quiver(px, py, pz, dx, dy, dz, color=arrow_color,
              length=35, normalize=True, arrow_length_ratio=0.3, linewidth=2.5)

# 画起点和终点
ax.scatter(df['X'].iloc[0], df['Y'].iloc[0], df['Z'].iloc[0], color='blue', s=150, marker='o', label='起点')
ax.scatter(df['X'].iloc[-1], df['Y'].iloc[-1], df['Z'].iloc[-1], color='red', s=150, marker='*', label='终点')

# ==========================================
# 5. 图表视角与 UI 排版调校
# ==========================================
# 在图表右侧加上专业的 Colorbar 颜色图例
sm = plt.cm.ScalarMappable(cmap=cmap, norm=norm)
sm.set_array([])
cbar = fig.colorbar(sm, ax=ax, shrink=0.6, pad=0.1)
cbar.set_label('距冰山安全间距 (m)', fontsize=12, fontweight='bold')

# 视角与排版
ax.set_xlim(0, 1000)
ax.set_ylim(0, 1000)
ax.set_zlim(-180, 0)
ax.set_xlabel('X (m)', fontsize=12)
ax.set_ylabel('Y (m)', fontsize=12)
ax.set_zlabel('深度 Z (m)', fontsize=12)
ax.set_title('基于真实 CSV 数据的 AUV 峡谷避障姿态热力图', fontsize=18, fontweight='bold', pad=20)
ax.view_init(elev=45, azim=-60) # 稍微抬高俯视角，看峡谷全貌更清晰
ax.legend(loc='upper right', fontsize=12)

plt.tight_layout()
plt.show()
