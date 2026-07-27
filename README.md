# 基于 A* 与 State-Lattice 的水下 AUV 避障轨迹规划

> Underwater AUV obstacle-avoidance trajectory planning — a hierarchical **global A\* + local State-Lattice** architecture with receding-horizon execution.

![AUV 峡谷避障姿态热力图](auv_trajectory.png)

## 项目简介

一个水下自主航行器（AUV）的**分层轨迹规划器**：先用 **A\*** 在占据栅格上做**全局路径搜索**，再用 **State-Lattice** 在偏航-深度状态空间做**局部精细避障**，通过滚动时域逐周期重规划。"全局引导 + 局部避障"的分层架构与自动驾驶路径规划一脉相承。

## 核心特性

- 🗺️ **全局规划（A\*）**：将冰山膨胀为障碍栅格，8 连通 A\* + 欧氏启发式，搜索全局可行路径并简化为少量航点
- 🎯 **局部规划（State-Lattice）**：在偏航角 × 深度上离散采样 35 条候选轨迹，Hermite 样条生成运动学可行曲线
- ⚙️ **滚动时域执行**：逐周期重规划、仅执行最优轨迹首点（Receding Horizon，类 MPC 思想）
- 📊 **多目标代价函数**：横向偏差 CTE + 障碍势场（inverse-square）+ 姿态平滑加权
- 🚧 **运动学约束过滤**：俯仰角、转弯半径硬约束，保证轨迹物理可行

## 技术栈

`Python` · `NumPy` · `Pandas` · `Matplotlib`

## 目录结构

```
.
├── AUV路径规划.py          # 主程序：A* 全局 + State-Lattice 局部规划 + 滚动时域仿真（输出轨迹 CSV）
├── 读取数据画图.py     # 读取 CSV → 3D 避障姿态热力图（auv_trajectory.png）
├── auv_trajectory.png # 3D 避障姿态热力图（README 主图）
└── README.md
```

## 快速开始

```bash
# 1. 安装依赖
pip install numpy pandas matplotlib

# 2. 运行主规划器（输出 AUV 轨迹 CSV）
python AUV路径规划.py

# 3. 绘制 3D 避障姿态热力图
python 读取数据画图.py
```

## 算法说明

| 模块 | 方法 | 作用 |
|------|------|------|
| 全局规划 | A\* on occupancy grid | 在冰山环境中搜出全局可行路径 |
| 局部规划 | State-Lattice sampling | 在 35 条候选轨迹中选最优 |
| 轨迹生成 | Hermite 样条 | 同时约束起止位置与朝向的平滑曲线 |
| 执行策略 | Receding Horizon | 每周期重规划、只执行首点 |
| 评估 | 多目标代价函数 | CTE + 障碍势场 + 平滑度加权 |

## 路线图

- [x] A\* 全局路径规划
- [x] State-Lattice 局部规划 + 滚动时域
- [x] 多目标代价函数 + 运动学约束过滤
- [ ] AUV 6-DOF 动力学建模（动力学可行性验证）
- [ ] 规划过程可视化动画
- [ ] 动态障碍避让

