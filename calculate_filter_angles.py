#!/usr/bin/env python3
"""
Mid360 LiDAR 车体遮挡角度计算工具

根据每个 LiDAR 的外参和车体尺寸，计算每个 LiDAR 应过滤的水平/俯仰角度范围，
以消除车体外饰面反射造成的镜像点云。

原理:
  每个 LiDAR 安装在车体某个拐角附近。从安装位置看，车体的两条相邻边
  (如前保险杠和左侧面) 各延伸到一个远端拐角。这两个远端拐角在 LiDAR 本体
  坐标系下的方位角，就是遮挡区的边界。

用法: uv run python calculate_filter_angles.py
"""

import json
import os
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ============================================================
#  可调参数 —— 根据实际车辆修改
# ============================================================

CONFIG_FILE = "MID360_config.json"

# 车体包围盒 (mm)，坐标系: x 前, y 左, z 上
# 默认值根据 LiDAR 安装位置 + 合理外扩推算
VEHICLE_BODY = {
    "front_x": 2000,  # 车头 x
    "rear_x": -550,  # 车尾 x
    "left_y": 700,  # 左侧 y (+)
    "right_y": -700,  # 右侧 y (-)
    "top_z": 1500,  # 车顶 z
    "bottom_z": -200,  # 车体下沿 z
}

ANGULAR_MARGIN = 5.0  # 安全余量 (度)

# Mid360 FOV
MID360_V_FOV = (-7.0, 52.0)

# LiDAR 名称 (根据 y正=左 的坐标约定推断)
LIDAR_NAMES = {
    "192.168.1.101": "Front-Left",
    "192.168.1.102": "Rear-Left",
    "192.168.1.103": "Front-Right",
    "192.168.1.104": "Rear-Right",
}

LIDAR_COLORS = {
    "Front-Left": "#E74C3C",
    "Rear-Left": "#3498DB",
    "Front-Right": "#2ECC71",
    "Rear-Right": "#F39C12",
}

# ============================================================
#  核心计算
# ============================================================


def rotation_matrix_zyx(yaw_deg, pitch_deg, roll_deg):
    """ZYX 欧拉角 -> 旋转矩阵 (LiDAR -> 车体)"""
    y, p, r = np.radians(yaw_deg), np.radians(pitch_deg), np.radians(roll_deg)
    cy, sy = np.cos(y), np.sin(y)
    cp, sp = np.cos(p), np.sin(p)
    cr, sr = np.cos(r), np.sin(r)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def normalize_angle(a):
    """归一化到 [-180, 180]"""
    return (a + 180) % 360 - 180


def arc_span_ccw(start, end):
    """从 start 到 end 逆时针方向的弧长 (度)"""
    return (end - start) % 360 or 360


def in_arc_ccw(theta, start, end):
    """theta 是否在 start->end 逆时针弧上"""
    return (theta - start) % 360 <= (end - start) % 360


def box_corners_3d(vbox):
    """车体包围盒的 8 个 3D 顶点"""
    fx, rx = vbox["front_x"], vbox["rear_x"]
    ly, ry = vbox["left_y"], vbox["right_y"]
    tz, bz = vbox["top_z"], vbox["bottom_z"]
    return np.array([
        [fx, ly, tz], [fx, ly, bz],  # FL-top, FL-bot
        [fx, ry, tz], [fx, ry, bz],  # FR-top, FR-bot
        [rx, ly, tz], [rx, ly, bz],  # RL-top, RL-bot
        [rx, ry, tz], [rx, ry, bz],  # RR-top, RR-bot
    ])


def compute_filter_for_lidar(lidar_cfg, vbox):
    ext = lidar_cfg["extrinsic_parameter"]
    T = np.array([ext["x"], ext["y"], ext["z"]], dtype=float)
    R = rotation_matrix_zyx(ext["yaw"], ext["pitch"], ext["roll"])
    R_inv = R.T

    px, py = T[0], T[1]
    fx, rx = vbox["front_x"], vbox["rear_x"]
    ly, ry = vbox["left_y"], vbox["right_y"]

    # ---- 1) 水平 (Azimuth): 2D 几何, 用 4 个俯视拐角 ----
    corners = {
        "FL": (fx, ly),
        "FR": (fx, ry),
        "RL": (rx, ly),
        "RR": (rx, ry),
    }
    adjacent_far = {
        "FL": ("FR", "RL"),
        "FR": ("FL", "RR"),
        "RL": ("FL", "RR"),
        "RR": ("FR", "RL"),
    }

    dists = {k: np.hypot(c[0] - px, c[1] - py) for k, c in corners.items()}
    nearest_key = min(dists, key=dists.get)
    far_key1, far_key2 = adjacent_far[nearest_key]
    fc1 = corners[far_key1]
    fc2 = corners[far_key2]

    def veh_dir_to_lidar_az(target_xy):
        d_veh = np.array([target_xy[0] - px, target_xy[1] - py, 0.0])
        d_lid = R_inv @ d_veh
        return float(np.degrees(np.arctan2(d_lid[1], d_lid[0])))

    az1 = veh_dir_to_lidar_az(fc1)
    az2 = veh_dir_to_lidar_az(fc2)

    if in_arc_ccw(0, az1, az2):
        free_s, free_e = az1, az2
    else:
        free_s, free_e = az2, az1

    free_span = arc_span_ccw(free_s, free_e)

    free_s_m = normalize_angle(free_s + ANGULAR_MARGIN)
    free_e_m = normalize_angle(free_e - ANGULAR_MARGIN)
    free_span_m = max(free_span - 2 * ANGULAR_MARGIN, 0)
    block_span_m = 360.0 - free_span_m

    block_s_m = free_e_m
    block_e_m = free_s_m

    # ---- 2) 俯仰 (Elevation): 用 8 个 3D 角点 ----
    # 凸多面体从外部看, 角度极值一定出现在顶点上, 8 个角点足够
    corners_3d = box_corners_3d(vbox)
    pts_lidar = (R_inv @ (corners_3d - T).T).T  # (8, 3)

    r_xy = np.sqrt(pts_lidar[:, 0] ** 2 + pts_lidar[:, 1] ** 2)
    azimuths_3d = np.degrees(np.arctan2(pts_lidar[:, 1], pts_lidar[:, 0]))
    elevations_3d = np.degrees(np.arctan2(pts_lidar[:, 2], r_xy))

    # 只取方位角落在遮挡区内的角点
    in_block = np.array(
        [in_arc_ccw(az, block_s_m, block_e_m) for az in azimuths_3d]
    )

    if np.any(in_block):
        el_min_raw = float(elevations_3d[in_block].min())
        el_max_raw = float(elevations_3d[in_block].max())
    else:
        el_min_raw = 0.0
        el_max_raw = 0.0

    # 加余量后钳位到 Mid360 垂直 FOV
    el_min = max(el_min_raw - ANGULAR_MARGIN, MID360_V_FOV[0])
    el_max = min(el_max_raw + ANGULAR_MARGIN, MID360_V_FOV[1])

    name = LIDAR_NAMES.get(lidar_cfg["ip"], lidar_cfg["ip"])
    return {
        "ip": lidar_cfg["ip"],
        "name": name,
        "position": T,
        "R": R,
        "nearest_corner": nearest_key,
        "far_corners": (far_key1, far_key2),
        "boundary_az": (az1, az2),
        "free_az_start": free_s_m,
        "free_az_end": free_e_m,
        "free_az_span": free_span_m,
        "block_az_start": block_s_m,
        "block_az_end": block_e_m,
        "block_az_span": block_span_m,
        "filter_el_min": el_min,
        "filter_el_max": el_max,
        "el_min_raw": el_min_raw,
        "el_max_raw": el_max_raw,
    }


# ============================================================
#  可视化 (English labels to avoid CJK font issues)
# ============================================================


def visualize(results, vbox, output_path):
    fig = plt.figure(figsize=(24, 18))
    fig.suptitle(
        "Mid360 LiDAR Vehicle Body Filter Angle Analysis",
        fontsize=16,
        fontweight="bold",
        y=0.99,
    )

    # ------ 1. Top-down view (top-left) ------
    ax1 = fig.add_subplot(2, 2, 1)
    ax1.set_title(
        "Top-Down View  (Vehicle Frame: X fwd, Y left)", fontsize=12, fontweight="bold"
    )
    ax1.set_xlabel("X (mm) - Forward")
    ax1.set_ylabel("Y (mm) - Left")
    ax1.set_aspect("equal")
    ax1.grid(True, alpha=0.25)

    # Vehicle body
    bx = [
        vbox["rear_x"],
        vbox["front_x"],
        vbox["front_x"],
        vbox["rear_x"],
        vbox["rear_x"],
    ]
    by = [
        vbox["right_y"],
        vbox["right_y"],
        vbox["left_y"],
        vbox["left_y"],
        vbox["right_y"],
    ]
    ax1.fill(bx, by, alpha=0.10, color="gray")
    ax1.plot(bx, by, "k-", lw=2, label="Vehicle body")
    cx = (vbox["front_x"] + vbox["rear_x"]) / 2
    ax1.annotate(
        "",
        xy=(vbox["front_x"] + 400, 0),
        xytext=(cx, 0),
        arrowprops=dict(arrowstyle="->", color="black", lw=1.5),
    )
    ax1.text(vbox["front_x"] + 450, 0, "Front", va="center", fontsize=9)
    ax1.plot(0, 0, "k+", ms=12, mew=2)
    ax1.text(50, -100, "Origin", fontsize=8)

    for res in results:
        color = LIDAR_COLORS.get(res["name"], "purple")
        pos = res["position"]
        R = res["R"]

        # Position marker
        ax1.plot(pos[0], pos[1], "o", color=color, ms=10, zorder=5)
        ax1.annotate(
            res["name"],
            (pos[0], pos[1]),
            textcoords="offset points",
            xytext=(8, 10),
            fontsize=9,
            color=color,
            fontweight="bold",
        )

        # Forward direction arrow
        fwd = R @ np.array([1, 0, 0])
        al = 600
        ax1.annotate(
            "",
            xy=(pos[0] + fwd[0] * al, pos[1] + fwd[1] * al),
            xytext=(pos[0], pos[1]),
            arrowprops=dict(arrowstyle="->", color=color, lw=2.5),
        )

        # Free zone boundary rays
        for a_deg in [res["free_az_start"], res["free_az_end"]]:
            d_lid = np.array([np.cos(np.radians(a_deg)), np.sin(np.radians(a_deg)), 0])
            d_veh = R @ d_lid
            rl = 2800
            ax1.plot(
                [pos[0], pos[0] + d_veh[0] * rl],
                [pos[1], pos[1] + d_veh[1] * rl],
                "--",
                color=color,
                alpha=0.6,
                lw=1.5,
            )

        # Fill free zone fan (green)
        fs, fe = res["free_az_start"], res["free_az_end"]
        if in_arc_ccw(0, fs, fe):
            # simple sweep
            if fs < fe:
                thetas = np.linspace(np.radians(fs), np.radians(fe), 100)
            else:
                thetas = np.concatenate(
                    [
                        np.linspace(np.radians(fs), np.pi, 50),
                        np.linspace(-np.pi, np.radians(fe), 50),
                    ]
                )
        else:
            thetas = np.linspace(np.radians(fe), np.radians(fs), 100)

        fan_r = 2500
        fan_x, fan_y = [pos[0]], [pos[1]]
        for th in thetas:
            d_lid = np.array([np.cos(th), np.sin(th), 0])
            d_veh = R @ d_lid
            fan_x.append(pos[0] + d_veh[0] * fan_r)
            fan_y.append(pos[1] + d_veh[1] * fan_r)
        fan_x.append(pos[0])
        fan_y.append(pos[1])
        ax1.fill(fan_x, fan_y, alpha=0.08, color="green")

        # Fill blocked zone fan (red, thin)
        bs, be = res["block_az_start"], res["block_az_end"]
        if bs < be:
            thetas_b = np.linspace(np.radians(bs), np.radians(be), 120)
        else:
            thetas_b = np.concatenate(
                [
                    np.linspace(np.radians(bs), np.pi, 60),
                    np.linspace(-np.pi, np.radians(be), 60),
                ]
            )
        bfan_x, bfan_y = [pos[0]], [pos[1]]
        for th in thetas_b:
            d_lid = np.array([np.cos(th), np.sin(th), 0])
            d_veh = R @ d_lid
            bfan_x.append(pos[0] + d_veh[0] * fan_r * 0.5)
            bfan_y.append(pos[1] + d_veh[1] * fan_r * 0.5)
        bfan_x.append(pos[0])
        bfan_y.append(pos[1])
        ax1.fill(bfan_x, bfan_y, alpha=0.12, color="red")

    ax1.legend(loc="lower left", fontsize=8)

    # ------ 2. Polar plots (right side, 2x2) ------
    for idx, res in enumerate(results):
        ax = fig.add_subplot(2, 4, 3 + (idx // 2) * 4 + (idx % 2), projection="polar")
        name = res["name"]
        color = LIDAR_COLORS.get(name, "purple")
        ax.set_title(
            f'{name}\n{res["ip"]}', fontsize=9, fontweight="bold", color=color, pad=20
        )

        # Blocked zone (red)
        bs, be = res["block_az_start"], res["block_az_end"]
        if bs <= be:
            th_block = np.linspace(np.radians(bs), np.radians(be), 200)
        else:
            th_block = np.concatenate(
                [
                    np.linspace(np.radians(bs), np.pi, 100),
                    np.linspace(-np.pi, np.radians(be), 100),
                ]
            )
        ax.fill_between(th_block, 0, 1, alpha=0.30, color="red")

        # Free zone (green)
        fs, fe = res["free_az_start"], res["free_az_end"]
        if in_arc_ccw(0, fs, fe):
            if fs < fe:
                th_free = np.linspace(np.radians(fs), np.radians(fe), 200)
            else:
                th_free = np.concatenate(
                    [
                        np.linspace(np.radians(fs), np.pi, 100),
                        np.linspace(-np.pi, np.radians(fe), 100),
                    ]
                )
        else:
            th_free = np.linspace(np.radians(min(fs, fe)), np.radians(max(fs, fe)), 200)
        ax.fill_between(th_free, 0, 1, alpha=0.18, color="green")

        # Boundary lines
        for a in [bs, be]:
            ax.plot([np.radians(a)] * 2, [0, 1.05], "r-", lw=2)

        # Forward marker
        ax.plot([0, 0], [0, 1.15], "k-", lw=1.5, alpha=0.5)
        ax.annotate("FWD", xy=(0, 1.22), fontsize=7, ha="center")

        ax.set_ylim(0, 1.35)
        ax.set_yticks([])
        ax.set_theta_zero_location("E")
        ax.set_theta_direction(1)
        ax.set_thetagrids(
            range(0, 360, 45),
            ["0", "45", "90", "135", "180", "-135", "-90", "-45"],
            fontsize=7,
        )

        ax.annotate(
            f'Free: {res["free_az_span"]:.1f} deg',
            xy=(0.5, -0.06),
            xycoords="axes fraction",
            ha="center",
            fontsize=8,
            fontweight="bold",
            color="green",
        )
        ax.annotate(
            f'Blocked: {res["block_az_span"]:.1f} deg',
            xy=(0.5, -0.14),
            xycoords="axes fraction",
            ha="center",
            fontsize=8,
            fontweight="bold",
            color="red",
        )

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    plt.savefig(output_path, dpi=150, bbox_inches="tight")
    print(f"\nVisualization saved: {output_path}")


# ============================================================
#  Main
# ============================================================


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(script_dir, CONFIG_FILE), "r") as f:
        config = json.load(f)

    vb = VEHICLE_BODY
    print("=" * 65)
    print("  Mid360 LiDAR Vehicle Body Filter Angle Calculator")
    print("=" * 65)
    print(f"\n  Vehicle body bounding box (adjustable at top of script):")
    print(
        f"    front_x = {vb['front_x']}  rear_x = {vb['rear_x']}  "
        f"(length {vb['front_x']-vb['rear_x']} mm)"
    )
    print(
        f"    left_y  = {vb['left_y']}   right_y = {vb['right_y']}  "
        f"(width  {vb['left_y']-vb['right_y']} mm)"
    )
    print(
        f"    top_z   = {vb['top_z']}  bottom_z = {vb['bottom_z']}  "
        f"(height {vb['top_z']-vb['bottom_z']} mm)"
    )
    print(f"    Angular margin: {ANGULAR_MARGIN} deg")

    results = []
    for lidar in config["lidar_configs"]:
        res = compute_filter_for_lidar(lidar, VEHICLE_BODY)
        results.append(res)
        ext = lidar["extrinsic_parameter"]
        print(f"\n  {'─'*55}")
        print(f"  {res['name']}  ({res['ip']})")
        print(f"    Position : ({ext['x']}, {ext['y']}, {ext['z']}) mm")
        print(
            f"    Rotation : roll={ext['roll']:.2f}  pitch={ext['pitch']:.2f}  yaw={ext['yaw']:.2f}"
        )
        print(
            f"    Nearest corner: {res['nearest_corner']}  "
            f"Far corners: {res['far_corners']}"
        )
        print(f"    --- Azimuth (horizontal) ---")
        print(
            f"      BLOCK range: [{res['block_az_start']:.1f} deg, "
            f"{res['block_az_end']:.1f} deg]  span={res['block_az_span']:.1f} deg"
        )
        print(
            f"      FREE  range: [{res['free_az_start']:.1f} deg, "
            f"{res['free_az_end']:.1f} deg]  span={res['free_az_span']:.1f} deg"
        )
        print(f"    --- Elevation (pitch) ---")
        print(
            f"      Raw range:   [{res['el_min_raw']:.1f} deg, {res['el_max_raw']:.1f} deg]"
        )
        print(
            f"      With margin: [{res['filter_el_min']:.1f} deg, "
            f"{res['filter_el_max']:.1f} deg]  "
            f"(clamped to FOV [{MID360_V_FOV[0]}, {MID360_V_FOV[1]}])"
        )

    # Visualization
    out = os.path.join(script_dir, "lidar_filter_visualization.png")
    visualize(results, VEHICLE_BODY, out)

    # Copy-paste summary
    print(f"\n{'='*65}")
    print("  RECOMMENDED FILTER SETTINGS")
    print("=" * 65)
    print("  (Blind zone = angles to BLOCK; ROI = angles to KEEP)\n")
    for r in results:
        print(f"  {r['name']} ({r['ip']}):")
        print(
            f"    Blind Zone (block)  azimuth: "
            f"[{r['block_az_start']:.1f}, {r['block_az_end']:.1f}]  "
            f"({r['block_az_span']:.1f} deg)"
        )
        print(
            f"    ROI (keep)          azimuth: "
            f"[{r['free_az_start']:.1f}, {r['free_az_end']:.1f}]  "
            f"({r['free_az_span']:.1f} deg)"
        )
        print(
            f"    Blind Zone          elevation: "
            f"[{r['filter_el_min']:.1f}, {r['filter_el_max']:.1f}]"
        )
        print()


if __name__ == "__main__":
    main()
