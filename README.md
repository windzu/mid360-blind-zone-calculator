# Mid360 LiDAR Vehicle Body Filter Angle Calculator

Mid360 LiDAR 车体遮挡过滤角度计算工具。用于计算安装在车辆四个拐角的 Livox Mid360 LiDAR 应配置的盲区 (Blind Zone) 角度范围，以消除车体外饰面反射造成的镜像点云。

## 问题背景

车辆外饰面（漆面、镀铬件等）存在反射，导致 LiDAR 扫描到车体方向时产生镜像/鬼影点云。Mid360 支持通过设置水平 (Azimuth) 和俯仰 (Elevation) 角度范围来过滤指定区域的点云。本工具自动计算每个 LiDAR 对应的过滤角度。

## 计算原理

### 水平角度 (Azimuth)

每个 LiDAR 安装在车体某个拐角附近，从安装位置看，车体的两条相邻边（如前保险杠和侧面板）各延伸到一个远端拐角：

```
        Front Edge
   RL ─────────────── RR
   |                   |
   | Left         Right|
   | Edge         Edge |
   |       * LiDAR     |
   FL ─────────────── FR  ← Nearest corner (最近拐角)
        ↑           ↑
       fc2         fc1     ← Far corners (远端拐角)
```

两个远端拐角 (fc1, fc2) 的方向向量从车体坐标系变换到 LiDAR 本体坐标系后，计算其方位角，即为遮挡区的左右边界。包含 LiDAR 前方 0° 的那段弧为自由区（保留），补弧为遮挡区（过滤），再各加安全余量。

### 俯仰角度 (Elevation)

车体包围盒是凸多面体，从外部观测点看角度极值一定出现在顶点上，因此只需将 8 个 3D 顶点变换到 LiDAR 坐标系，筛选落在遮挡方位角范围内的顶点，取其俯仰角的 min/max 即可。最后加余量并钳位到 Mid360 垂直 FOV [-7°, 52°]。

## 项目结构

```
.
├── MID360_config.json              # Livox Mid360 LiDAR 配置文件 (含外参)
├── calculate_filter_angles.py      # 过滤角度计算脚本
├── lidar_filter_visualization.png  # 运行后生成的可视化图
├── pyproject.toml                  # 项目依赖
└── README.md
```

## 快速开始

### 环境要求

- Python >= 3.12
- [uv](https://docs.astral.sh/uv/) 包管理器

### 安装与运行

```bash
# 安装依赖
uv sync

# 运行计算
uv run python calculate_filter_angles.py
```

运行后会输出每个 LiDAR 的推荐过滤角度，并生成 `lidar_filter_visualization.png` 可视化图。

## 配置说明

### LiDAR 配置 (`MID360_config.json`)

标准的 Livox Mid360 配置文件，包含 4 个 LiDAR 的外参：

| LiDAR | IP | 安装位置 | Yaw |
|---|---|---|---|
| 101 | 192.168.1.101 | 左前角 (Front-Left) | 47.6° |
| 102 | 192.168.1.102 | 左后角 (Rear-Left) | 132.0° |
| 103 | 192.168.1.103 | 右前角 (Front-Right) | -52.4° |
| 104 | 192.168.1.104 | 右后角 (Rear-Right) | -135.8° |

### 车体参数 (`calculate_filter_angles.py` 顶部)

车体包围盒默认值根据 LiDAR 安装位置推算，**请根据实际车辆尺寸修改**：

```python
VEHICLE_BODY = {
    "front_x":  2000,   # 车头前端 x (mm)
    "rear_x":  -550,    # 车尾后端 x (mm)
    "left_y":   700,    # 左侧边缘 y (mm)
    "right_y": -700,    # 右侧边缘 y (mm)
    "top_z":   1500,    # 车顶 z (mm)
    "bottom_z": -200,   # 车体下沿 z (mm)
}

ANGULAR_MARGIN = 5.0    # 角度安全余量 (度)
```

坐标系约定：**x 前, y 左, z 上**，单位 mm。

## 输出结果详解

以 **Front-Left (192.168.1.101)** 为例，完整输出如下：

```
  Front-Left  (192.168.1.101)
    Position : (2102, 718, 1180) mm
    Rotation : roll=-175.79  pitch=-16.12  yaw=47.64
    Nearest corner: FL  Far corners: ('FR', 'RL')
    --- Azimuth (horizontal) ---
      BLOCK range: [136.4 deg, -126.1 deg]  span=97.4 deg
      FREE  range: [-126.1 deg, 136.4 deg]  span=262.6 deg
    --- Elevation (pitch) ---
      Raw range:   [-27.8 deg, 70.4 deg]
      With margin: [-7.0 deg, 52.0 deg]  (clamped to FOV [-7.0, 52.0])
```

### 逐项说明

| 字段 | 含义 |
|---|---|
| **Position** | LiDAR 在车体坐标系中的安装位置 (mm)。(2102, 718, 1180) 表示原点前方 2102mm、左侧 718mm、高 1180mm |
| **Rotation** | LiDAR 的安装姿态 (欧拉角)。roll≈-176° 说明 LiDAR 倒装；yaw=47.6° 说明朝左前方 |
| **Nearest corner: FL** | 该 LiDAR 最靠近车体的**左前角** (Front-Left corner) |
| **Far corners: (FR, RL)** | 从最近拐角沿两条相邻边延伸到的两个远端拐角：右前角 FR 和左后角 RL |

### 水平角 (Azimuth) 解读

```
BLOCK range: [136.4°, -126.1°]  span=97.4°
FREE  range: [-126.1°, 136.4°]  span=262.6°
```

- 角度定义在 **LiDAR 本体坐标系**中：0° = LiDAR 正前方，正值逆时针（向左），负值顺时针（向右）
- **BLOCK [136.4°, -126.1°]**：从 136.4° 逆时针经过 ±180°（LiDAR 正后方）到 -126.1°，这段 97.4° 的弧朝向车体内侧，需要过滤掉
- **FREE [-126.1°, 136.4°]**：从 -126.1° 逆时针经过 0°（LiDAR 正前方）到 136.4°，这段 262.6° 的弧朝向车体外侧环境，保留

示意图（LiDAR 本体坐标系俯视）：

```
               90° (左)
                |
                |
  136.4° ------+           BLOCK 范围
  /     ██████████████         从 136.4°
 |  ███ 车体方向 █████         逆时针经过 ±180°
  \     ██████████████         到 -126.1°
 -126.1°-------+           共 97.4°
                |
  FREE 范围     |
  从 -126.1°    0° (前方/FWD)
  经过 0°
  到 136.4°
  共 262.6°   -90° (右)
```

### 俯仰角 (Elevation) 解读

```
Raw range:   [-27.8°, 70.4°]
With margin: [-7.0°, 52.0°]  (clamped to FOV [-7.0, 52.0])
```

- **Raw range**：车体包围盒 8 个顶点在 LiDAR 坐标系中的俯仰角极值。-27.8° 对应车体底部（LiDAR 下方），70.4° 对应车体顶部（LiDAR 近处上方）
- **With margin**：加 5° 余量后钳位到 Mid360 的垂直 FOV [-7°, 52°]。由于 Raw 范围已超出 FOV 两端，最终结果等于完整 FOV
- **含义**：在遮挡方位角范围内，车体在俯仰方向上完全覆盖了 Mid360 的垂直视场，因此只需按水平角过滤即可

### 推荐配置汇总

| LiDAR | 遮挡范围 (Blind Zone) | 遮挡角度 | 保留范围 (ROI) | 保留角度 | 俯仰过滤 |
|---|---|---|---|---|---|
| Front-Left (.101) | [136.4°, -126.1°] | 97.4° | [-126.1°, 136.4°] | 262.6° | [-7.0°, 52.0°] |
| Rear-Left (.102) | [125.5°, -134.2°] | 100.3° | [-134.2°, 125.5°] | 259.7° | [-7.0°, 52.0°] |
| Front-Right (.103) | [122.4°, -139.8°] | 97.8° | [-139.8°, 122.4°] | 262.2° | [-7.0°, 52.0°] |
| Rear-Right (.104) | [131.0°, -130.7°] | 98.3° | [-130.7°, 131.0°] | 261.7° | [-7.0°, 52.0°] |

> 所有角度均在 LiDAR 本体坐标系中，0° = LiDAR 正前方。
> Blind Zone 的角度范围为从 start 逆时针到 end（经过 ±180° 后方）。

## 可视化说明

运行后生成 `lidar_filter_visualization.png`：

![可视化结果](lidar_filter_visualization.png)

### 俯视图（左上）

- **黑色矩形**：车体包围盒轮廓
- **彩色圆点**：4 个 LiDAR 的安装位置
- **彩色实线箭头**：每个 LiDAR 的正前方朝向（0° 方向在车体坐标系中的投影）
- **彩色虚线**：自由区 (FREE) 的两条边界射线
- **绿色半透明扇形**：自由区 — 该 LiDAR 能有效感知环境的角度范围（保留）
- **红色半透明扇形**：遮挡区 — 朝向车体内侧的角度范围（过滤掉）

可以看到每个 LiDAR 的绿色扇形都朝向车体外侧，红色扇形覆盖车体方向。四个 LiDAR 的绿色扇形合并后可覆盖车辆周围完整 360°。

### 极坐标图（右侧 2x2）

每个 LiDAR 单独一张极坐标图，视角为 **LiDAR 本体坐标系**：

- **圆心** = LiDAR 位置
- **0° (FWD)** = LiDAR 正前方（右侧）
- **绿色区域** = 自由区 (FREE)，包含 0° 前方
- **红色区域** = 遮挡区 (BLOCK)，位于 LiDAR 后方（±180° 附近）
- **红色径向线** = 遮挡区的起止边界
- 底部标注 Free/Blocked 角度值

从极坐标图可以直观看到：每个 LiDAR 约 **97°~100°** 的后方区域被车体遮挡，约 **260°~263°** 的前方和侧方区域为有效感知范围。
