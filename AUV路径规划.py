import numpy as np
import pandas as pd
import os

# 获取脚本所在目录，确保文件保存在脚本位置
try:
    script_dir = os.path.dirname(os.path.abspath(__file__))
except NameError:
    script_dir = os.getcwd()

# ==========================================
# 1. 物理环境与参数设置 (严谨的数学模型)
# ==========================================
# 三座深水冰山 (圆柱体，直插海底)
icebergs = [
    {'x': 300, 'y': 400, 'r': 140},  # 左侧冰山
    {'x': 600, 'y': 550, 'r': 150},  # 右侧冰山 (与左侧形成 45 米宽的缝隙)
    {'x': 350, 'y': 800, 'r': 130}   # 顶部冰山 (与右侧形成 73 米宽的缝隙)
]

# AUV 物理极限约束 (硬约束，超越直接否决)
MAX_PITCH_DEG = 20.0       # 最大允许俯仰角 20 度
MIN_TURN_RADIUS = 15.0     # 最小转弯半径 15 米
SAFE_CLEARANCE = 2.0       # 绝对防撞死区 2 米

# ==========================================
# 2. 核心数学工具：3D 埃尔米特样条曲线 (Hermite Spline)
# ==========================================
def generate_hermite_spline(p0, t0, p1, t1, num_points=10):
    """
    根据起点位姿和终点位姿，生成平滑的 3D 轨迹。
    p0, p1: 起点和终点坐标 (X, Y, Z)
    t0, t1: 起点和终点的切线向量 (代表姿态)
    """
    s = np.linspace(0, 1, num_points)
    # Hermite 基函数
    h00 = 2*s**3 - 3*s**2 + 1
    h10 = s**3 - 2*s**2 + s
    h01 = -2*s**3 + 3*s**2
    h11 = s**3 - s**2
    
    # 矩阵化计算轨迹点
    path = np.outer(h00, p0) + np.outer(h10, t0) + np.outer(h01, p1) + np.outer(h11, t1)
    return path

def check_kinematic_constraints(path):
    """验证曲线是否超越 AUV 物理极限 (曲率和仰角)"""
    # 计算位移差分
    dp = np.diff(path, axis=0)
    # 计算每一步的 Pitch 角
    horizontal_dist = np.linalg.norm(dp[:, :2], axis=1)
    pitch_angles = np.degrees(np.arctan2(dp[:, 2], horizontal_dist))
    
    if np.max(np.abs(pitch_angles)) > MAX_PITCH_DEG:
        return False # 仰角过大，物理不可行
        
    # 计算近似水平曲率
    yaw_angles = np.arctan2(dp[:, 1], dp[:, 0])
    dyaw = np.abs(np.diff(np.unwrap(yaw_angles)))
    ds = np.linalg.norm(dp[:-1], axis=1)
    curvatures = dyaw / np.maximum(ds, 0.001)
    
    if np.max(curvatures) > (1.0 / MIN_TURN_RADIUS):
        return False # 转弯太急，物理不可行
        
    return True

# ==========================================
# 3. 距离与代价评估函数
# ==========================================
def get_clearances(x, y, z):
    """计算到冰山和冰盖的间距"""
    min_obs_dist = float('inf')
    for ib in icebergs:
        d = np.sqrt((x - ib['x'])**2 + (y - ib['y'])**2) - ib['r']
        if d < min_obs_dist: min_obs_dist = d
    
    canopy_dist = abs(z) # 冰盖在 Z=0 处
    return min_obs_dist, canopy_dist

def calc_cross_track_error(pos, w1, w2):
    """计算交叉横向误差 (点到线段的垂直距离)"""
    line_vec = w2 - w1
    pos_vec = pos - w1
    line_len = np.linalg.norm(line_vec)
    if line_len == 0: return np.linalg.norm(pos_vec)
    # 向量叉乘求垂直投影
    cross_prod = np.cross(line_vec, pos_vec)
    return np.linalg.norm(cross_prod) / line_len

# ==========================================
# 3.5 全局路径规划：A* 在占据栅格上搜索（替代硬编码航点）
# ==========================================
# 思路：把三座冰山铺成 2D 俯视占据栅格，A* 从起点搜到终点，
#       得到一条全局可行路径，再简化成少量航点，作为局部 State-Lattice 的引导。
GRID_X_MIN, GRID_X_MAX = 0.0, 700.0
GRID_Y_MIN, GRID_Y_MAX = 0.0, 1000.0
GRID_CELL    = 10.0   # 栅格分辨率（米）：越小越精细越慢
GRID_INFLATE = 8.0    # 障碍膨胀余量（冰山半径外再加的安全距离，米）

def build_occupancy_grid():
    """生成 2D 占据栅格：被任意冰山（半径+膨胀余量）覆盖的格子标 1=障碍，否则 0=free。"""
    nx = int((GRID_X_MAX - GRID_X_MIN) / GRID_CELL) + 1
    ny = int((GRID_Y_MAX - GRID_Y_MIN) / GRID_CELL) + 1
    grid = np.zeros((nx, ny), dtype=np.int8)
    for i in range(nx):
        for j in range(ny):
            cx = GRID_X_MIN + i * GRID_CELL
            cy = GRID_Y_MIN + j * GRID_CELL
            for ib in icebergs:
                if np.hypot(cx - ib['x'], cy - ib['y']) < ib['r'] + GRID_INFLATE:
                    grid[i, j] = 1
                    break
    return grid

def _world_to_grid(x, y):
    return int(round((x - GRID_X_MIN) / GRID_CELL)), int(round((y - GRID_Y_MIN) / GRID_CELL))

def _grid_to_world(i, j):
    return GRID_X_MIN + i * GRID_CELL, GRID_Y_MIN + j * GRID_CELL

def astar(grid, start_ij, goal_ij):
    """8 连通 A*，启发式用欧氏距离。返回网格坐标路径 [(i,j),...]，找不到返回 None。"""
    import heapq
    nx, ny = grid.shape
    neighbors = [(-1,-1),(-1,0),(-1,1),(0,-1),(0,1),(1,-1),(1,0),(1,1)]
    def h(a, b): return np.hypot(a[0]-b[0], a[1]-b[1])
    open_heap = [(h(start_ij, goal_ij), 0.0, start_ij)]
    came_from = {}
    gscore = {start_ij: 0.0}
    while open_heap:
        _, g, current = heapq.heappop(open_heap)
        if current == goal_ij:
            path = [current]
            while current in came_from:
                current = came_from[current]
                path.append(current)
            return path[::-1]
        if g > gscore.get(current, 1e9):
            continue  # 过期的旧条目，跳过
        for dx, dy in neighbors:
            nb = (current[0]+dx, current[1]+dy)
            if not (0 <= nb[0] < nx and 0 <= nb[1] < ny):
                continue
            if grid[nb] == 1:
                continue
            ng = g + np.hypot(dx, dy)
            if ng < gscore.get(nb, 1e9):
                gscore[nb] = ng
                came_from[nb] = current
                heapq.heappush(open_heap, (ng + h(nb, goal_ij), ng, nb))
    return None

def simplify_to_waypoints(path_ij, depth=-80.0, min_sep=30.0):
    """把 A* 网格路径简化成少量航点：先保留转角，再合并距离过近的航点（消除对角阶梯）。"""
    # 1) 只保留转角（方向改变的点）
    keep = [path_ij[0]]
    for k in range(1, len(path_ij) - 1):
        prev, cur, nxt = path_ij[k-1], path_ij[k], path_ij[k+1]
        d1 = (cur[0]-prev[0], cur[1]-prev[1])
        d2 = (nxt[0]-cur[0], nxt[1]-cur[1])
        if d1 != d2:
            keep.append(cur)
    keep.append(path_ij[-1])
    # 2) 合并世界坐标距离 < min_sep 的相邻航点（首末必留）
    merged = [keep[0]]
    for i in range(1, len(keep) - 1):
        wx, wy = _grid_to_world(*keep[i])
        lx, ly = _grid_to_world(*merged[-1])
        if np.hypot(wx - lx, wy - ly) >= min_sep:
            merged.append(keep[i])
    merged.append(keep[-1])
    return [np.array([*_grid_to_world(i, j), depth]) for i, j in merged]

# ==========================================
# 4. 真实的滚动时域主循环
# ==========================================
print(">> 初始化 AUV 真·3D State-Lattice 仿真引擎...")

# 起点与全局目标
pos = np.array([100.0, 100.0, -80.0])
yaw = np.radians(45.0) # 初始车头朝向
pitch = 0.0
GOAL_X, GOAL_Y = 600.0, 950.0

# —— A* 全局规划：在冰山占据栅格上搜出全局可行路径，作为局部规划的引导航点 ——
_grid = build_occupancy_grid()
_path_ij = astar(_grid, _world_to_grid(pos[0], pos[1]), _world_to_grid(GOAL_X, GOAL_Y))
if _path_ij is None:
    raise RuntimeError("A* 找不到可行路径！请减小 GRID_INFLATE 或检查起终点是否落在障碍内。")
global_waypoints = simplify_to_waypoints(_path_ij, depth=-80.0)
global_waypoints[-1][2] = -50.0   # 终点驶出峡谷后爬升
print(f">> A* 全局规划完成：共 {len(global_waypoints)} 个引导航点")
for _k, _w in enumerate(global_waypoints):
    print(f"     wp[{_k}] = [{_w[0]:.0f}, {_w[1]:.0f}, {_w[2]:.0f}]")
wp_idx = 0

data_log = []
lookahead_dist = 30.0 # 每次向前看 30 米
step_exec = 1        # 【滚动时域精华】：沿生成曲线只取第 1 个点执行

for step in range(300):
    target_wp = global_waypoints[wp_idx]
    
    # 如果离当前临时航点较近，切换下一个点
    if np.linalg.norm(pos - target_wp) < 50.0 and wp_idx < len(global_waypoints)-1:
        wp_idx += 1
        target_wp = global_waypoints[wp_idx]
        
    # 到达最终终点
    if np.linalg.norm(pos - global_waypoints[-1]) < 30.0:
        print(f">> 抵达最终目标点！总步数: {step}")
        break

    # 计算全局引导方向
    dir_to_wp = target_wp - pos
    global_yaw = np.arctan2(dir_to_wp[1], dir_to_wp[0])
    
    best_cost = float('inf')
    best_next_state = None
    
    # -----------------------------------------------------
    # 【撒网阶段】：3D 状态空间离散采样
    # -----------------------------------------------------
    # 当前姿态向量
    t0 = np.array([np.cos(yaw)*np.cos(pitch), np.sin(yaw)*np.cos(pitch), np.sin(pitch)]) * lookahead_dist
    
    for d_yaw in np.linspace(-np.radians(45), np.radians(45), 7):
        for d_z in [-10.0, -5.0, 0.0, 5.0, 10.0]: # 深度采样
            
            # 目标位置
            target_yaw = global_yaw + d_yaw
            target_pos = pos + np.array([
                lookahead_dist * np.cos(target_yaw), 
                lookahead_dist * np.sin(target_yaw), 
                d_z
            ])
            # 限制不能冲出水面
            if target_pos[2] > -5.0: continue
            
            # 目标姿态向量 (强迫到达时车头对准下一个全局航点)
            t1 = np.array([np.cos(global_yaw), np.sin(global_yaw), 0]) * lookahead_dist
            
            # -----------------------------------------------------
            # 【曲线生成与物理审查】
            # -----------------------------------------------------
            # 利用 Hermite 样条生成平滑曲线 (10 个插值点)
            traj = generate_hermite_spline(pos, t0, target_pos, t1, num_points=10)
            
            if not check_kinematic_constraints(traj):
                continue # 【剔除！】转弯太急或仰角太大，AUV 开不过去
                
            # -----------------------------------------------------
            # 【代价评估 (Cost Evaluation)】
            # -----------------------------------------------------
            end_p = traj[-1]
            dist_obs, dist_canopy = get_clearances(end_p[0], end_p[1], end_p[2])
            
            if dist_obs < SAFE_CLEARANCE: continue # 撞冰山死刑
            
            # 1. 引导线偏差代价 (横向交叉误差)
            cost_cte = calc_cross_track_error(end_p, pos, target_wp) * 5.0
            
            # 2. 障碍净空惩罚（inverse-square 势场：越靠近冰山/冰盖，惩罚越大）
            cost_hydro = (5000.0 / max(dist_obs, 0.1)**2) + (3000.0 / max(dist_canopy, 0.1)**2)
            
            # 3. 姿态平稳代价 (惩罚剧烈转向)
            cost_smooth = abs(d_yaw) * 10.0
            
            total_cost = cost_cte + cost_hydro + cost_smooth
            
            if total_cost < best_cost:
                best_cost = total_cost
                # 记录最优轨迹的下一个执行点及其姿态
                dp = traj[step_exec] - pos
                best_next_state = {
                    'pos': traj[step_exec],
                    'yaw': np.arctan2(dp[1], dp[0]),
                    'pitch': np.arctan2(dp[2], np.linalg.norm(dp[:2])),
                    'obs_c': dist_obs,
                    'canopy_c': dist_canopy,
                    'h_cost': cost_hydro
                }
                
    if best_next_state is None:
        print(">> [错误] 陷入死锁，无法找到满足物理约束的安全路径！")
        break
        
    # -----------------------------------------------------
    # 【执行并记录日志】
    # -----------------------------------------------------
    pos = best_next_state['pos']
    yaw = best_next_state['yaw']
    pitch = best_next_state['pitch']
    
    data_log.append({
        'Step': step,
        'X': pos[0], 'Y': pos[1], 'Z': pos[2],
        'Yaw_deg': np.degrees(yaw),
        'Pitch_deg': np.degrees(pitch),
        'Clearance_Iceberg': best_next_state['obs_c'],
        'Clearance_Canopy': best_next_state['canopy_c'],
        'Hydro_Cost': best_next_state['h_cost']
    })

import time

# ==========================================
# 5. 导出完美的科研数据 (带时间戳防覆盖)
# ==========================================
df = pd.DataFrame(data_log)

# 生成当前时间的字符串，例如：20260414_220530 (年月日_时分秒)
timestamp = time.strftime("%Y%m%d_%H%M%S")
save_filename = f'AUV_Lattice_Data_{timestamp}.csv'

# 导出数据
df.to_csv(save_filename, index=False)

print(f">> [成功] 仿真数据已存档为 '{save_filename}'")
print(f">> [成功] 仿真完成！数据集包含 {len(df)} 步结果（全局 A* 引导 + 局部 State-Lattice 规划，运动学模型）。")