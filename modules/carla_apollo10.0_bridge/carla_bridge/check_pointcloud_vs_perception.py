#!/usr/bin/env python3
"""
点云 vs 感知对照工具

核心逻辑：
  每帧同时拿到点云和感知输出，
  对感知检测到的每个目标，统计点云里落在其box内的点数。
  同时记录"当前点云在各个空间区域的密度分布"。
  
  关键问题：有点云轮廓但没有识别框 → 到底是box内点数不够，还是坐标对不上？

用法（Orin容器内）：
  export PYTHONPATH=/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python/cyber/python:/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python:$PYTHONPATH
  python3 check_pointcloud_vs_perception.py
"""

import sys, math, time, os
from collections import defaultdict

for p in [
    "/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python/cyber/python",
    "/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python"
]:
    if p not in sys.path:
        sys.path.insert(0, p)

try:
    import cyber_py3.cyber as cyber
    from modules.common_msgs.perception_msgs.perception_obstacle_pb2 import PerceptionObstacles
    from modules.common_msgs.sensor_msgs.pointcloud_pb2 import PointCloud
    from modules.common_msgs.localization_msgs.localization_pb2 import LocalizationEstimate
except ImportError as e:
    print(f"[ERROR] {e}")
    sys.exit(1)

# ── Topic 常量 ───────────────────────────────────────────────
LIDAR_TOPIC        = "/apollo/sensor/velodyne64/compensator/PointCloud2"
OBSTACLE_TOPIC     = "/apollo/perception/obstacles"
LOCALIZATION_TOPIC = "/apollo/localization/pose"

# ── 外参读取 ──────────────────────────────────────────────────
EXTRINSICS_PATH = "/apollo_workspace/modules/drivers/lidar/velodyne/params/velodyne64_novatel_extrinsics.yaml"

def read_extrinsics(path):
    trans = [0.0, 0.0, 0.0]
    quat  = [0.0, 0.0, 0.0, 1.0]
    section = None
    try:
        with open(path) as f:
            for line in f:
                s = line.strip()
                if "translation:" in s: section = "trans"; continue
                if "rotation:"    in s: section = "rot";   continue
                if "child_frame"  in s: break
                if section == "trans":
                    if   s.startswith("x:"): trans[0] = float(s.split(":")[1])
                    elif s.startswith("y:"): trans[1] = float(s.split(":")[1])
                    elif s.startswith("z:"): trans[2] = float(s.split(":")[1])
                elif section == "rot":
                    if   s.startswith("x:"): quat[0] = float(s.split(":")[1])
                    elif s.startswith("y:"): quat[1] = float(s.split(":")[1])
                    elif s.startswith("z:"): quat[2] = float(s.split(":")[1])
                    elif s.startswith("w:"): quat[3] = float(s.split(":")[1])
    except Exception as e:
        print(f"[WARN] 外参读取失败: {e}")
    print(f"[INFO] 外参 translation=({trans[0]:.3f},{trans[1]:.3f},{trans[2]:.3f})")
    print(f"[INFO] 外参 rotation=({quat[0]:.4f},{quat[1]:.4f},{quat[2]:.4f},{quat[3]:.4f})")
    return trans, quat

def quat_to_matrix(q):
    qx,qy,qz,qw = q
    return [
        [1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
        [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
        [2*(qx*qz-qy*qw),   2*(qy*qz+qx*qw),   1-2*(qx*qx+qy*qy)]
    ]

def transform_pt(R, t, p):
    return [
        R[0][0]*p[0]+R[0][1]*p[1]+R[0][2]*p[2]+t[0],
        R[1][0]*p[0]+R[1][1]*p[1]+R[1][2]*p[2]+t[1],
        R[2][0]*p[0]+R[2][1]*p[1]+R[2][2]*p[2]+t[2],
    ]

# ── 点是否在box内 ─────────────────────────────────────────────
def point_in_box_3d(pt, cx, cy, cz, L, W, H, theta, expand=0.0):
    dx, dy, dz = pt[0]-cx, pt[1]-cy, pt[2]-cz
    c, s = math.cos(-theta), math.sin(-theta)
    lx =  dx*c - dy*s
    ly =  dx*s + dy*c
    return (abs(lx) <= L/2+expand and
            abs(ly) <= W/2+expand and
            abs(dz) <= H/2+expand)

# ── 点云在某区域的密度分布 ────────────────────────────────────
def pc_density_grid(world_pts, ego_x, ego_y, grid=5, max_dist=60):
    """
    以ego为中心，把点云投影到水平网格，统计每格点数。
    返回 dict: (i,j) → count，i=前后格，j=左右格
    """
    counts = defaultdict(int)
    for p in world_pts:
        rx = p[0] - ego_x
        ry = p[1] - ego_y
        d  = math.hypot(rx, ry)
        if d > max_dist:
            continue
        gi = int(rx / grid)
        gj = int(ry / grid)
        counts[(gi, gj)] += 1
    return counts

# ── 主诊断类 ─────────────────────────────────────────────────
class Checker:
    def __init__(self):
        self.running   = True
        self.frame_no  = 0

        # 最新点云（LiDAR坐标系 原始点）
        self.latest_lidar_pts  = []   # [(x,y,z,intensity)]
        self.latest_pc_ts      = 0.0
        # 最新点云（World坐标系，由外参变换后）
        self.latest_world_pts  = []

        # 定位
        self.ego_x = 0.0
        self.ego_y = 0.0
        self.ego_z = 0.0
        self.ego_yaw = 0.0
        self.ego_pose_ready = False

        # 外参
        self.extr_t, extr_q = read_extrinsics(EXTRINSICS_PATH)
        self.extr_R = quat_to_matrix(extr_q)

        # 统计
        self.frame_records = []   # 每帧结果

        import signal
        signal.signal(signal.SIGINT, lambda *a: setattr(self, 'running', False))

    # ── 点云回调 ──────────────────────────────────────────────
    def on_pointcloud(self, data):
        if not self.running:
            return
        ts = data.header.timestamp_sec if data.header.HasField("timestamp_sec") else 0
        self.latest_pc_ts = ts

        pts = [(p.x, p.y, p.z, p.intensity) for p in data.point]
        self.latest_lidar_pts = pts

        # 把LiDAR点变换到Novatel坐标系（外参），再叠加ego定位到世界系
        R, t = self.extr_R, self.extr_t
        world_pts = []
        if self.ego_pose_ready:
            cos_y = math.cos(self.ego_yaw)
            sin_y = math.sin(self.ego_yaw)
            for p in pts:
                # step1: LiDAR → Novatel
                nx = R[0][0]*p[0]+R[0][1]*p[1]+R[0][2]*p[2]+t[0]
                ny = R[1][0]*p[0]+R[1][1]*p[1]+R[1][2]*p[2]+t[1]
                nz = R[2][0]*p[0]+R[2][1]*p[1]+R[2][2]*p[2]+t[2]
                # step2: Novatel → World（ego yaw旋转 + ego平移）
                wx = cos_y*nx - sin_y*ny + self.ego_x
                wy = sin_y*nx + cos_y*ny + self.ego_y
                wz = nz + self.ego_z
                world_pts.append((wx, wy, wz, p[3]))
        self.latest_world_pts = world_pts

    # ── 定位回调 ──────────────────────────────────────────────
    def on_localization(self, data):
        p = data.pose
        self.ego_x = p.position.x
        self.ego_y = p.position.y
        self.ego_z = p.position.z
        # 从四元数算yaw
        q = p.orientation
        self.ego_yaw = math.atan2(
            2*(q.qw*q.qz + q.qx*q.qy),
            1 - 2*(q.qy*q.qy + q.qz*q.qz)
        )
        self.ego_pose_ready = True

    # ── 感知回调（核心分析在这里）─────────────────────────────
    def on_obstacles(self, data):
        if not self.running:
            return
        self.frame_no += 1
        ts = data.header.timestamp_sec if data.header.HasField("timestamp_sec") else 0

        # 时间戳对齐检查
        dt = abs(ts - self.latest_pc_ts)
        n_pc_pts   = len(self.latest_lidar_pts)
        n_world_pts = len(self.latest_world_pts)
        obs_count  = len(data.perception_obstacle)

        frame_result = {
            "frame": self.frame_no,
            "ts": ts,
            "dt_pc": dt,
            "n_pc": n_pc_pts,
            "obs_count": obs_count,
            "ego_x": self.ego_x,
            "ego_y": self.ego_y,
            "obstacles": []
        }

        # ── 点云z分层统计（在LiDAR坐标系下）──────────────────
        z_layers = {
            "z>0":      sum(1 for p in self.latest_lidar_pts if p[2] > 0),
            "z[-1,0]":  sum(1 for p in self.latest_lidar_pts if -1 <= p[2] < 0),
            "z[-2,-1]": sum(1 for p in self.latest_lidar_pts if -2 <= p[2] < -1),
            "z[-2.6,-2]":sum(1 for p in self.latest_lidar_pts if -2.6<=p[2]<-2),
            "z<-2.6":   sum(1 for p in self.latest_lidar_pts if p[2] < -2.6),
        }

        # ── 点云水平密度网格（以ego为中心，世界坐标）──────────
        density_grid = {}
        if n_world_pts > 0:
            density_grid = pc_density_grid(
                self.latest_world_pts, self.ego_x, self.ego_y,
                grid=5, max_dist=60)

        # ── 对每个障碍物做点云覆盖分析 ───────────────────────
        for obj in data.perception_obstacle:
            oid   = obj.id
            otype = {0:"UNKNOWN",1:"UNKNOWN_MOV",2:"UNKNOWN_UNMOV",
                     3:"PEDESTRIAN",4:"BICYCLE",5:"VEHICLE"}.get(obj.type, f"T{obj.type}")
            cx, cy, cz = obj.position.x, obj.position.y, obj.position.z
            L  = obj.length if obj.HasField("length") else 0
            W  = obj.width  if obj.HasField("width")  else 0
            H  = obj.height if obj.HasField("height") else 0
            theta = obj.theta
            conf  = obj.confidence if obj.HasField("confidence") else -1
            dist_ego = math.hypot(cx - self.ego_x, cy - self.ego_y)

            # 统计world坐标系下box内/box外1m内的点数
            pts_in      = 0
            pts_near    = 0
            intensities_in = []

            for wp in self.latest_world_pts:
                if point_in_box_3d(wp, cx, cy, cz, L, W, H, theta, expand=0.0):
                    pts_in += 1
                    intensities_in.append(wp[3])
                elif point_in_box_3d(wp, cx, cy, cz, L, W, H, theta, expand=1.0):
                    pts_near += 1

            int_mean = sum(intensities_in)/len(intensities_in) if intensities_in else 0

            obs_info = {
                "id": oid, "type": otype,
                "cx": cx, "cy": cy, "cz": cz,
                "L": L, "W": W, "H": H, "theta": theta,
                "conf": conf, "dist_ego": dist_ego,
                "pts_in": pts_in,
                "pts_near": pts_near,
                "int_mean": int_mean,
            }
            frame_result["obstacles"].append(obs_info)

            # 实时打印（只打印VEHICLE和异常情况）
            if otype == "VEHICLE" or pts_in < 3:
                warn = ""
                if pts_in == 0 and pts_near > 0:
                    warn = " ⚠ BOX内无点但附近有点→box可能太小或坐标偏移"
                elif pts_in == 0 and pts_near == 0:
                    warn = " ❌ BOX内外均无点→该位置点云缺失"
                elif pts_in < 5:
                    warn = f" ⚠ 点数极少({pts_in}个)→检测极不稳定"
                print(f"[{self.frame_no:>4}] {otype:10} id={oid:4} "
                      f"d_ego={dist_ego:5.1f}m "
                      f"box({L:.1f},{W:.1f},{H:.1f}) "
                      f"conf={conf:.2f} "
                      f"pts_in={pts_in:3} pts_near={pts_near:3} "
                      f"int={int_mean:.0f}"
                      f"{warn}")

        # 帧摘要（只在有感知输出时打印z分层）
        if obs_count > 0 or self.frame_no % 50 == 0:
            print(f"  PC z分层: {z_layers}  总点数={n_pc_pts}  dt_pc={dt*1000:.1f}ms")

        # ── density_grid ALERT：有点云但感知没有对应框 ──────────
        # 只在ego位置已知、且有点云的情况下检查
        if density_grid and self.ego_pose_ready:
            for (gi, gj), cnt in sorted(density_grid.items(), key=lambda x: -x[1])[:8]:
                grid_center_x = gi * 5 + 2.5 + self.ego_x
                grid_center_y = gj * 5 + 2.5 + self.ego_y
                # 只关注ego周围25m以内的格子
                if abs(gi * 5) > 25 or abs(gj * 5) > 25:
                    continue
                # 点数超过50才值得关注（排除地面噪声）
                if cnt < 50:
                    continue
                # 检查这个格子附近有没有感知输出的框
                has_box = any(
                    abs(obs["cx"] - grid_center_x) < 5 and
                    abs(obs["cy"] - grid_center_y) < 5
                    for obs in frame_result["obstacles"]
                )
                if not has_box:
                    rel_x = gi * 5  # 相对ego的x偏移
                    rel_y = gj * 5  # 相对ego的y偏移
                    dist  = math.hypot(rel_x, rel_y)
                    print(f"  [ALERT] 帧{self.frame_no} 有点云({cnt}点)但无检测框 "
                          f"ego相对位置≈({rel_x:+.0f},{rel_y:+.0f})m "
                          f"dist≈{dist:.1f}m "
                          f"世界坐标≈({grid_center_x:.1f},{grid_center_y:.1f})")

        frame_result["z_layers"] = z_layers
        frame_result["density_grid"] = density_grid
        self.frame_records.append(frame_result)

    # ── 最终汇总报告 ─────────────────────────────────────────
    def report(self):
        print("\n" + "="*70)
        print("汇总分析")
        print("="*70)

        all_vehicles = []
        pts_in_list  = []
        pts_near_list = []
        zero_in_nonzero_near = 0  # box内无点但附近有点（box对不上）
        zero_both = 0             # box内外都没点（点云缺失）

        for fr in self.frame_records:
            for obs in fr["obstacles"]:
                if obs["type"] == "VEHICLE":
                    all_vehicles.append(obs)
                    pts_in_list.append(obs["pts_in"])
                    pts_near_list.append(obs["pts_near"])
                    if obs["pts_in"] == 0 and obs["pts_near"] > 0:
                        zero_in_nonzero_near += 1
                    elif obs["pts_in"] == 0 and obs["pts_near"] == 0:
                        zero_both += 1

        if not all_vehicles:
            print("未收到任何VEHICLE检测记录")
            return

        n = len(all_vehicles)
        avg_pts_in   = sum(pts_in_list)  / n
        avg_pts_near = sum(pts_near_list)/ n

        print(f"VEHICLE总记录: {n}条")
        print(f"  平均pts_in_box: {avg_pts_in:.1f}  (>20为充足，5-20临界，<5严重不足)")
        print(f"  平均pts_near_box: {avg_pts_near:.1f}")
        print()

        # 分桶
        buckets = {"0": 0, "1-5": 0, "6-20": 0, "21-50": 0, ">50": 0}
        for v in pts_in_list:
            if v == 0:      buckets["0"] += 1
            elif v <= 5:    buckets["1-5"] += 1
            elif v <= 20:   buckets["6-20"] += 1
            elif v <= 50:   buckets["21-50"] += 1
            else:           buckets[">50"] += 1
        print("pts_in_box分布:")
        for k, c in buckets.items():
            bar = "█" * (c * 30 // max(n, 1))
            print(f"  {k:>6}点: {c:4}条 ({c*100//n:2}%) {bar}")
        print()

        # 根因判定
        print("根因判定:")
        if zero_in_nonzero_near > n * 0.3:
            print(f"  🔴 {zero_in_nonzero_near}/{n}条记录：box内无点但附近有点")
            print(f"     → 坐标对齐偏差 或 box尺寸估计严重偏小")
            print(f"     → 问题在坐标变换/外参，不是点云缺失")
        elif zero_both > n * 0.3:
            print(f"  🔴 {zero_both}/{n}条记录：box内外均无点")
            print(f"     → 该位置真的没有点云，问题在LiDAR覆盖/点云密度")
        elif avg_pts_in < 5:
            print(f"  🔴 平均仅{avg_pts_in:.1f}个点/目标")
            print(f"     → 点云密度不足，模型输入特征太少→检测不稳定")
        elif avg_pts_in < 20:
            print(f"  🟡 平均{avg_pts_in:.1f}个点/目标，接近临界")
            print(f"     → 建议开启帧融合(enable_fuse_frames)提升等效密度")
        else:
            print(f"  🟢 平均{avg_pts_in:.1f}个点/目标，点云密度充足")
            print(f"     → 问题在模型置信度/分类，不是点云")

        print()

        # 按距离分桶
        by_dist = defaultdict(list)
        for obs in all_vehicles:
            b = int(obs["dist_ego"] / 10) * 10
            by_dist[b].append(obs)
        print("VEHICLE pts_in_box 按真实距离分桶:")
        print(f"  {'距离':>8} {'样本':>6} {'pts_in均值':>12} {'pts_near均值':>14} {'conf均值':>10}")
        for b in sorted(by_dist.keys()):
            rs = by_dist[b]
            ap = sum(r["pts_in"]   for r in rs)/len(rs)
            an = sum(r["pts_near"] for r in rs)/len(rs)
            ac = sum(r["conf"]     for r in rs)/len(rs)
            print(f"  {b:>4}-{b+9:<4}m {len(rs):>6} {ap:>12.1f} {an:>14.1f} {ac:>10.3f}")

    def run(self):
        print("点云 vs 感知对照工具启动")
        print(f"外参文件: {EXTRINSICS_PATH}")
        print("按 Ctrl+C 停止并输出汇总\n")

        cyber.init("pc_vs_perc")
        node = cyber.Node("pc_vs_perc")
        node.create_reader(LIDAR_TOPIC,        PointCloud,           self.on_pointcloud)
        node.create_reader(OBSTACLE_TOPIC,     PerceptionObstacles,  self.on_obstacles)
        node.create_reader(LOCALIZATION_TOPIC, LocalizationEstimate, self.on_localization)

        deadline = time.time() + 300
        while self.running and time.time() < deadline and not cyber.is_shutdown():
            time.sleep(0.1)

        cyber.shutdown()
        self.report()
        print("\n完成")


if __name__ == "__main__":
    Checker().run()
