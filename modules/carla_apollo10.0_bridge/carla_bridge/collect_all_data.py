#!/usr/bin/env python3
"""
综合数据采集脚本 v1 —— 一次性采集所有需要的数据

设计原则: 采集一帧, 立即写一帧, 绝不丢数据.

采集信息:
  配置层: 外参、CARLA设置
  每帧CARLA Ground Truth: 所有NPC的精确位置/尺寸/朝向, ego位姿
  每帧原始点云: 总点数, 每个NPC真实bbox内的点数 + 强度
  每帧Apollo感知输出: 每个障碍物的完整信息
  每帧匹配结果: 哪个NPC被检测到/漏检/误报, 以及漏检根因分类

日志格式: 行日志, 每条记录一行, 便于grep/awk分析.
  标签行: [CONFIG] [FRAME] [GT_EGO] [GT_NPC] [PC] [PC_ON_NPC] [OBS] [MATCH] [MISS] [SUMMARY]

用法 (Orin容器内):
  export PYTHONPATH=/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python/cyber/python:/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python:$PYTHONPATH
  python3 modules/carla_apollo10.0_bridge/carla_bridge/tools/collect_all_data.py

日志输出:  collect_all_data_YYYYMMDD_HHMMSS.log
"""

import sys, signal, math, time, os, threading, statistics
from datetime import datetime
from collections import defaultdict

# ============================================================
# 路径配置
# ============================================================
for p in ["/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python/cyber/python",
          "/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python"]:
    if p not in sys.path:
        sys.path.insert(0, p)

try:
    import cyber_py3.cyber as cyber
    from modules.common_msgs.perception_msgs.perception_obstacle_pb2 import PerceptionObstacles
    from modules.common_msgs.sensor_msgs.pointcloud_pb2 import PointCloud
    from modules.common_msgs.localization_msgs.localization_pb2 import LocalizationEstimate
except ImportError as e:
    print(f"[ERROR] 导入cyber失败: {e}")
    sys.exit(1)

try:
    import carla
    HAS_CARLA = True
except ImportError:
    HAS_CARLA = False

# ============================================================
# 常量
# ============================================================
LIDAR_TOPIC        = "/apollo/sensor/velodyne64/compensator/PointCloud2"
OBSTACLE_TOPIC     = "/apollo/perception/obstacles"
LOCALIZATION_TOPIC = "/apollo/localization/pose"
EXTRINSICS_PATH    = "/apollo_workspace/modules/drivers/lidar/velodyne/params/velodyne64_novatel_extrinsics.yaml"

LOG_DIR = os.path.dirname(os.path.abspath(__file__))
TIMESTAMP = datetime.now().strftime("%Y%m%d_%H%M%S")
LOG_FILE = os.path.join(LOG_DIR, f"collect_all_data_{TIMESTAMP}.log")

TYPE_NAMES = {
    0: "UNKNOWN", 1: "UNKNOWN_MOVABLE", 2: "UNKNOWN_UNMOVABLE",
    3: "PEDESTRIAN", 4: "BICYCLE", 5: "VEHICLE",
}

# ============================================================
# 工具函数
# ============================================================
def quaternion_to_matrix(q):
    qx, qy, qz, qw = q
    return [
        [1-2*(qy*qy+qz*qz), 2*(qx*qy-qz*qw),   2*(qx*qz+qy*qw)],
        [2*(qx*qy+qz*qw),   1-2*(qx*qx+qz*qz), 2*(qy*qz-qx*qw)],
        [2*(qx*qz-qy*qw),   2*(qy*qz+qx*qw),   1-2*(qx*qx+qy*qy)]
    ]

def quat_to_yaw(q):
    return math.atan2(2*(q.qw*q.qz + q.qx*q.qy), 1 - 2*(q.qy*q.qy + q.qz*q.qz))

def read_extrinsics(path):
    trans, quat = [0.0, 0.0, 2.4], [0.0, 0.0, 0.0, 1.0]
    section = None
    try:
        with open(path) as f:
            for line in f:
                s = line.strip()
                if "translation:" in s: section = "trans"; continue
                if "rotation:" in s: section = "rot"; continue
                if "child_frame" in s: break
                if section == "trans":
                    if s.startswith("x:"): trans[0] = float(s.split(":")[1])
                    elif s.startswith("y:"): trans[1] = float(s.split(":")[1])
                    elif s.startswith("z:"): trans[2] = float(s.split(":")[1])
                elif section == "rot":
                    if s.startswith("x:"): quat[0] = float(s.split(":")[1])
                    elif s.startswith("y:"): quat[1] = float(s.split(":")[1])
                    elif s.startswith("z:"): quat[2] = float(s.split(":")[1])
                    elif s.startswith("w:"): quat[3] = float(s.split(":")[1])
    except Exception as e:
        print(f"[WARN] 外参读取失败: {e}")
    return trans, quat

# ============================================================
# 主采集类
# ============================================================
class DataCollector:
    def __init__(self):
        self.running = True
        self.frame_no = 0
        self.log_fp = None
        self.start_time = time.time()

        # ---- CARLA连接信息 (P3机器) ----
        self.carla_host = "10.0.0.10"
        self.carla_port = 2000
        self.town = "Town01"
        self.sync_mode = True

        # ---- 外参 ----
        self.extr_t, extr_q = read_extrinsics(EXTRINSICS_PATH)
        self.extr_R = quaternion_to_matrix(extr_q)

        # ---- 线程锁 ----
        self.lock = threading.Lock()

        # ---- 最新数据缓存 ----
        self.latest_pc_ts = 0.0
        self.latest_pc_prev_ts = 0.0
        self.latest_loc_ts = 0.0
        self.latest_lidar_pts = []
        self.latest_world_pts = []
        self.latest_pc_frame = 0

        self.latest_ego_x = 0.0
        self.latest_ego_y = 0.0
        self.latest_ego_z = 0.0
        self.latest_ego_yaw = 0.0
        self.latest_ego_quat = (0.0, 0.0, 0.0, 1.0)
        self.ego_pose_ready = False

        # ---- CARLA GT (CARLA线程更新) ----
        self.carla_ego_gt = None
        self.carla_npcs = {}
        self.carla_connected = False

        # ---- 逐NPC累计统计 ----
        self.npc_stats = defaultdict(lambda: {
            "frames": 0, "detected": 0, "missed": 0,
            "missed_with_pts": 0, "missed_no_pts": 0,
            "type_ok": 0, "type_bad": 0,
            "confs": [], "pts_on_npc_list": [], "tracking_times": [],
        })

        signal.signal(signal.SIGINT, lambda *a: setattr(self, 'running', False))

    def log(self, msg):
        """写日志 (立即flush, 确保不丢数据)"""
        if self.log_fp:
            self.log_fp.write(msg + "\n")
            self.log_fp.flush()

    # ============================================================
    # Cyber回调
    # ============================================================
    def on_pointcloud(self, data):
        if not self.running: return
        ts = data.header.timestamp_sec if data.header.HasField("timestamp_sec") else 0
        pts = [(p.x, p.y, p.z, p.intensity) for p in data.point]
        with self.lock:
            self.latest_pc_ts = ts
            self.latest_lidar_pts = pts
            self.latest_pc_dt = ts - self.latest_pc_prev_ts if self.latest_pc_prev_ts > 0 else 0
            self.latest_pc_prev_ts = ts
            world_pts = []
            if self.ego_pose_ready and len(pts) > 0:
                R_extr, t_extr = self.extr_R, self.extr_t
                # ★ 使用完整的3x3旋转矩阵 (含pitch/roll/yaw)
                ego_R = quaternion_to_matrix(self.latest_ego_quat)
                for p in pts:
                    # LiDAR → Novatel (外参)
                    nx = R_extr[0][0]*p[0]+R_extr[0][1]*p[1]+R_extr[0][2]*p[2]+t_extr[0]
                    ny = R_extr[1][0]*p[0]+R_extr[1][1]*p[1]+R_extr[1][2]*p[2]+t_extr[1]
                    nz = R_extr[2][0]*p[0]+R_extr[2][1]*p[1]+R_extr[2][2]*p[2]+t_extr[2]
                    # Novatel → World (完整3D旋转 + 平移)
                    wx = ego_R[0][0]*nx + ego_R[0][1]*ny + ego_R[0][2]*nz + self.latest_ego_x
                    wy = ego_R[1][0]*nx + ego_R[1][1]*ny + ego_R[1][2]*nz + self.latest_ego_y
                    wz = ego_R[2][0]*nx + ego_R[2][1]*ny + ego_R[2][2]*nz + self.latest_ego_z
                    world_pts.append((wx, wy, wz, p[3]))
            self.latest_world_pts = world_pts
            self.latest_pc_frame += 1

    def on_localization(self, data):
        if not self.running: return
        with self.lock:
            p = data.pose
            self.latest_ego_x = p.position.x
            self.latest_ego_y = p.position.y
            self.latest_ego_z = p.position.z
            q = p.orientation
            self.latest_ego_quat = (q.qx, q.qy, q.qz, q.qw)
            self.latest_ego_yaw = quat_to_yaw(q)
            self.latest_loc_ts = data.header.timestamp_sec if data.header.HasField("timestamp_sec") else 0
            self.ego_pose_ready = True

    # ============================================================
    # CARLA线程
    # ============================================================
    def carla_thread_func(self):
        if not HAS_CARLA: return
        try:
            client = carla.Client(self.carla_host, self.carla_port)
            client.set_timeout(10.0)
            world = client.get_world()
            self.carla_connected = True
            print(f"[CARLA] ✅ 已连接: {self.carla_host}:{self.carla_port}")
        except Exception as e:
            print(f"[CARLA] ❌ 连接失败: {e}, 降级运行(无Ground Truth)")
            return

        while self.running:
            try:
                if self.sync_mode:
                    world.wait_for_tick(timeout=5.0)
                else:
                    time.sleep(0.1)

                actors = world.get_actors()
                vehicles = actors.filter("*vehicle*")
                walkers = actors.filter("*walker*")

                with self.lock:
                    self.carla_npcs = {}
                    ego_actor = None
                    for v in vehicles:
                        role = v.attributes.get("role_name", "")
                        if role in ("hero", "ego_vehicle"):
                            ego_actor = v
                            break

                    if ego_actor:
                        et = ego_actor.get_transform()
                        # Ego GT也在Apollo坐标系下记录
                        self.carla_ego_gt = {
                            "id": ego_actor.id,
                            "x": et.location.x,
                            "y": -et.location.y,           # CARLA→Apollo y取反
                            "z": et.location.z,
                            "roll": et.rotation.roll,
                            "pitch": -et.rotation.pitch,
                            "yaw": -math.radians(et.rotation.yaw),  # 度→弧度+取反
                            "vel": math.sqrt(ego_actor.get_velocity().x**2 +
                                             ego_actor.get_velocity().y**2),
                        }

                    def _carla_apollo(x, y, z, yaw_deg):
                        """CARLA坐标→Apollo坐标，(x, -y, z, -radians(yaw))"""
                        return (x, -y, z, -math.radians(yaw_deg))

                    for v in vehicles:
                        if ego_actor and v.id == ego_actor.id: continue
                        t = v.get_transform()
                        bbox = v.bounding_box
                        ext = bbox.extent
                        vel = v.get_velocity()
                        # ★ 修正: bbox几何中心 = transform * bbox.location (不是transform.location)
                        bbox_c = t.transform(bbox.location)
                        ax, ay, az, ayaw = _carla_apollo(
                            bbox_c.x, bbox_c.y, bbox_c.z, t.rotation.yaw)
                        act_x, act_y = t.location.x, -t.location.y

                        if self.carla_ego_gt:
                            eg = self.carla_ego_gt
                            dx, dy = ax - eg["x"], ay - eg["y"]
                            dist = math.hypot(dx, dy)
                            eyaw = eg["yaw"]
                            rel_fwd = dx*math.cos(eyaw) + dy*math.sin(eyaw)
                            rel_right = -dx*math.sin(eyaw) + dy*math.cos(eyaw)
                        else:
                            dist = rel_fwd = rel_right = 0.0
                        self.carla_npcs[v.id] = {
                            "type": "VEHICLE",
                            "x_apollo": ax, "y_apollo": ay, "z_apollo": az,
                            "yaw_apollo": ayaw,
                            "act_x_apollo": act_x, "act_y_apollo": act_y,
                            "x_carla": t.location.x, "y_carla": t.location.y,
                            "half_l": ext.x, "half_w": ext.y, "half_h": ext.z,
                            "length": ext.x*2, "width": ext.y*2, "height": ext.z*2,
                            "vel": math.sqrt(vel.x**2+vel.y**2+vel.z**2),
                            "dist": round(dist, 2),
                            "rel_fwd": round(rel_fwd, 2),
                            "rel_right": round(rel_right, 2),
                        }

                    for w in walkers:
                        t = w.get_transform()
                        bbox = w.bounding_box
                        ext = bbox.extent
                        vel = w.get_velocity()
                        bbox_c = t.transform(bbox.location)
                        ax, ay, az, ayaw = _carla_apollo(
                            bbox_c.x, bbox_c.y, bbox_c.z, t.rotation.yaw)
                        act_x, act_y = t.location.x, -t.location.y
                        if self.carla_ego_gt:
                            eg = self.carla_ego_gt
                            dx, dy = ax - eg["x"], ay - eg["y"]
                            dist = math.hypot(dx, dy)
                            eyaw = eg["yaw"]
                            rel_fwd = dx*math.cos(eyaw) + dy*math.sin(eyaw)
                            rel_right = -dx*math.sin(eyaw) + dy*math.cos(eyaw)
                        else:
                            dist = rel_fwd = rel_right = 0.0
                        self.carla_npcs[w.id] = {
                            "type": "PEDESTRIAN",
                            "x_apollo": ax, "y_apollo": ay, "z_apollo": az,
                            "yaw_apollo": ayaw,
                            "act_x_apollo": act_x, "act_y_apollo": act_y,
                            "x_carla": t.location.x, "y_carla": t.location.y,
                            "half_l": ext.x, "half_w": ext.y, "half_h": ext.z,
                            "length": ext.x*2, "width": ext.y*2, "height": ext.z*2,
                            "vel": math.sqrt(vel.x**2+vel.y**2+vel.z**2),
                            "dist": round(dist, 2),
                            "rel_fwd": round(rel_fwd, 2),
                            "rel_right": round(rel_right, 2),
                        }

            except Exception as e:
                if self.running:
                    print(f"[CARLA] 异常: {e}")
                time.sleep(0.5)

    # ============================================================
    # 感知回调 — 核心处理 + 立即写日志
    # ============================================================
    def on_obstacles(self, data):
        if not self.running: return
        self.frame_no += 1
        ts = data.header.timestamp_sec if data.header.HasField("timestamp_sec") else 0

        # 1. 获取所有最新数据 (加锁, 快照)
        with self.lock:
            lidar_pts = list(self.latest_lidar_pts)
            world_pts = list(self.latest_world_pts)
            pc_ts = self.latest_pc_ts
            loc_ts = getattr(self, 'latest_loc_ts', 0)
            ego_x, ego_y, ego_z = self.latest_ego_x, self.latest_ego_y, self.latest_ego_z
            ego_yaw = self.latest_ego_yaw
            ego_ok = self.ego_pose_ready
            carla_npcs = dict(self.carla_npcs)
            carla_ego = dict(self.carla_ego_gt) if self.carla_ego_gt else None

        n_total_pts = len(lidar_pts)
        dt_pc_ms = round((ts - pc_ts) * 1000, 1) if pc_ts > 0 else 0
        dt_loc_ms = round((pc_ts - loc_ts) * 1000, 1) if pc_ts > 0 and loc_ts > 0 else 0
        pc_frame_dt_ms = round(self.latest_pc_dt * 1000, 1) if hasattr(self, 'latest_pc_dt') else 0

        # ================================================================
        # 日志开始: [FRAME] 头
        # ================================================================
        self.log(f"[FRAME] {self.frame_no} ts={ts:.3f} ego_pose={ego_ok} "
                 f"n_pc_pts={n_total_pts} n_carla_npc={len(carla_npcs)} "
                 f"n_obs={len(data.perception_obstacle)} "
                 f"dt_pc_ms={dt_pc_ms} dt_loc_ms={dt_loc_ms} "
                 f"pc_frame_dt_ms={pc_frame_dt_ms}")

        # ================================================================
        # 日志: [GT_EGO] CARLA Ground Truth Ego
        # ================================================================
        if carla_ego:
            self.log(f"[GT_EGO] id={carla_ego['id']} "
                     f"pos=({carla_ego['x']:.3f},{carla_ego['y']:.3f},{carla_ego['z']:.3f}) "
                     f"yaw_apollo={carla_ego['yaw']:.3f}rad vel={carla_ego['vel']:.2f}")

        # ================================================================
        # 日志: [GT_NPC] CARLA Ground Truth 每个NPC (坐标已在Apollo右手系)
        # ================================================================
        for nid, npc in carla_npcs.items():
            self.log(f"[GT_NPC] id={nid} type={npc['type']} "
                     f"pos_apollo=({npc['x_apollo']:.3f},{npc['y_apollo']:.3f},{npc['z_apollo']:.3f}) "
                     f"pos_carla=({npc['x_carla']:.3f},{npc['y_carla']:.3f}) "
                     f"yaw_apollo={npc['yaw_apollo']:.3f}rad "
                     f"bbox=({npc['length']:.2f},{npc['width']:.2f},{npc['height']:.2f}) "
                     f"vel={npc['vel']:.2f} dist_ego={npc['dist']:.2f} "
                     f"rel_fwd={npc['rel_fwd']:.2f} rel_right={npc['rel_right']:.2f}")

        # ================================================================
        # 日志: [PC] 点云全局统计
        # ================================================================
        if lidar_pts:
            xs = [p[0] for p in lidar_pts]
            ys = [p[1] for p in lidar_pts]
            zs = [p[2] for p in lidar_pts]
            intensities = [p[3] for p in lidar_pts]
            z_layers = {
                "z>0": sum(1 for p in lidar_pts if p[2] > 0),
                "z[-1,0]": sum(1 for p in lidar_pts if -1 <= p[2] < 0),
                "z[-2,-1]": sum(1 for p in lidar_pts if -2 <= p[2] < -1),
                "z[-2.6,-2]": sum(1 for p in lidar_pts if -2.6 <= p[2] < -2),
                "z<-2.6": sum(1 for p in lidar_pts if p[2] < -2.6),
            }
            self.log(f"[PC] pts={n_total_pts} "
                     f"x=[{min(xs):.2f},{max(xs):.2f}] "
                     f"y=[{min(ys):.2f},{max(ys):.2f}] "
                     f"z=[{min(zs):.2f},{max(zs):.2f}] "
                     f"int_mean={statistics.mean(intensities):.1f} "
                     f"int_med={statistics.median(intensities):.1f} "
                     f"z_layers={z_layers}")
            # 世界坐标下的z分布 (验证坐标变换)
            if world_pts:
                wzs = [p[2] for p in world_pts]
                wz_mean = statistics.mean(wzs)
                near_pts = [p[2] for p in world_pts
                            if abs(p[0] - ego_x) < 2 and abs(p[1] - ego_y) < 2]
                wz_ground = statistics.median(near_pts) if len(near_pts) > 5 else wz_mean
                self.log(f"[PCW] z_world=[{min(wzs):.2f},{max(wzs):.2f}] "
                         f"z_mean={wz_mean:.2f} z_near_ego={wz_ground:.2f}")

        # ================================================================
        # 日志: [PC_ON_NPC] 原始点云打在CARLA真实bbox内的点数
        # ================================================================
        pc_on_npc = {}  # nid -> dict
        if not carla_npcs:
            self.log(f"[PC_ON_NPC] 无CARLA GT数据（CARLA未连接或无NPC）")
        elif world_pts:
            for nid, npc in carla_npcs.items():
                cos_y = math.cos(npc["yaw_apollo"])      # 已转Apollo弧度
                sin_y = math.sin(npc["yaw_apollo"])
                hl, hw, hh = npc["half_l"], npc["half_w"], npc["half_h"]
                cx, cy, cz = npc["x_apollo"], npc["y_apollo"], npc["z_apollo"]
                pts_in = 0
                pts_near = 0
                intensities_in = []
                for pw in world_pts:
                    dx = pw[0] - cx
                    dy = pw[1] - cy
                    dz = pw[2] - cz
                    lx = dx*cos_y + dy*sin_y
                    ly = -dx*sin_y + dy*cos_y
                    if abs(lx) <= hl and abs(ly) <= hw and abs(dz) <= hh:
                        pts_in += 1
                        intensities_in.append(pw[3])
                    elif abs(lx) <= hl+1.0 and abs(ly) <= hw+1.0 and abs(dz) <= hh+0.5:
                        pts_near += 1
                pc_on_npc[nid] = {
                    "pts": pts_in,
                    "pts_near": pts_near,
                    "int_mean": round(statistics.mean(intensities_in), 1) if intensities_in else 0,
                    "int_std": round(statistics.stdev(intensities_in), 1) if len(intensities_in) > 2 else 0,
                }
                self.log(f"[PC_ON_NPC] npc_id={nid} type={npc['type']} "
                         f"pts_in_gt_bbox={pts_in} pts_near_gt={pts_near} "
                         f"int_mean={pc_on_npc[nid]['int_mean']} int_std={pc_on_npc[nid]['int_std']} "
                         f"dist_ego={npc['dist']:.2f} rel_fwd={npc['rel_fwd']:.2f}")

        # ================================================================
        # 日志: [OBS] Apollo感知输出的每个障碍物
        # ================================================================
        obstacles = []
        detected_npc_ids = set()

        for obj in data.perception_obstacle:
            oid = obj.id
            otype = TYPE_NAMES.get(obj.type, f"T{obj.type}")
            cx, cy, cz = obj.position.x, obj.position.y, obj.position.z
            L = obj.length if obj.HasField("length") else 0
            W = obj.width if obj.HasField("width") else 0
            H = obj.height if obj.HasField("height") else 0
            theta = obj.theta
            conf = obj.confidence if obj.HasField("confidence") else -1
            tt = obj.tracking_time if obj.HasField("tracking_time") else -1
            vel_mag = math.sqrt(obj.velocity.x**2 + obj.velocity.y**2 + obj.velocity.z**2)
            dist_ego = math.hypot(cx - ego_x, cy - ego_y)

            # pts_in_box (世界坐标系点云)
            pts_in = 0
            pts_near = 0
            intensities_in = []
            if world_pts and L > 0.1 and W > 0.1:
                cos_t, sin_t = math.cos(-theta), math.sin(-theta)
                half_h = max(H/2.0, 0.5)
                for pw in world_pts:
                    dx = pw[0] - cx
                    dy = pw[1] - cy
                    dz = pw[2] - cz
                    lx = dx*cos_t - dy*sin_t
                    ly = dx*sin_t + dy*cos_t
                    if abs(lx) <= L/2 and abs(ly) <= W/2 and abs(dz) <= half_h:
                        pts_in += 1
                        intensities_in.append(pw[3])
                    elif abs(lx) <= L/2+1.0 and abs(ly) <= W/2+1.0 and abs(dz) <= half_h+0.5:
                        pts_near += 1
            int_mean = statistics.mean(intensities_in) if intensities_in else 0

            # 匹配GT NPC (在Apollo坐标系下)
            matched_npc = None
            match_dist = 999.0
            for nid, npc in carla_npcs.items():
                d = math.hypot(cx - npc["x_apollo"], cy - npc["y_apollo"])
                if d < match_dist and d < 2.5:
                    match_dist = d
                    matched_npc = nid
            if matched_npc is not None:
                detected_npc_ids.add(matched_npc)

            obs_entry = {
                "id": oid, "type": otype,
                "x": round(cx, 2), "y": round(cy, 2), "z": round(cz, 2),
                "L": round(L, 2), "W": round(W, 2), "H": round(H, 2),
                "theta": round(theta, 3),
                "conf": round(conf, 3), "tt": round(tt, 2),
                "vel": round(vel_mag, 2), "dist_ego": round(dist_ego, 2),
                "pts_in": pts_in, "pts_near": pts_near,
                "int_mean": round(int_mean, 1),
                "matched_npc": matched_npc, "match_dist": round(match_dist, 2) if matched_npc else None,
            }
            obstacles.append(obs_entry)

            sub_type = obj.sub_type if obj.HasField("sub_type") else -1
            # 写日志行
            match_str = f"match_npc={matched_npc} match_d={match_dist:.2f}" if matched_npc else "match_npc=None(假阳性)"
            self.log(f"[OBS] id={oid} type={otype} sub_type={sub_type} "
                     f"pos=({cx:.2f},{cy:.2f},{cz:.2f}) "
                     f"box=({L:.2f},{W:.2f},{H:.2f}) theta={theta:.3f} "
                     f"conf={conf:.3f} tt={tt:.2f} vel={vel_mag:.2f} "
                     f"dist_ego={dist_ego:.2f} pts_in={pts_in} pts_near={pts_near} "
                     f"int_mean={int_mean:.1f} {match_str}")

        # ================================================================
        # 逐NPC统计更新 (每帧每个NPC只计一次)
        # ================================================================
        for nid in detected_npc_ids:
            npc = carla_npcs.get(nid)
            if not npc: continue
            ns = self.npc_stats[nid]
            ns["frames"] += 1
            ns["detected"] += 1
            # 找置信度最高的匹配框
            best_conf = 0
            for o in obstacles:
                if o["matched_npc"] == nid and o["conf"] > best_conf:
                    best_conf = o["conf"]
            if best_conf > 0:
                ns["confs"].append(best_conf)
            # 取最大tracking_time
            best_tt = 0
            for o in obstacles:
                if o["matched_npc"] == nid and o["tt"] > best_tt:
                    best_tt = o["tt"]
            if best_tt > 0:
                ns["tracking_times"].append(best_tt)
            # 分类正确性
            gt_type = npc["type"]
            any_type_ok = any(o["matched_npc"] == nid and o["type"] == gt_type for o in obstacles)
            if any_type_ok:
                ns["type_ok"] += 1
            else:
                ns["type_bad"] += 1

        # ================================================================
        # 日志: [MISS] 漏检NPC分析
        # ================================================================
        missed_list = []
        for nid, npc in carla_npcs.items():
            if nid in detected_npc_ids:
                continue
            raw = pc_on_npc.get(nid, {})
            has_pts = raw.get("pts", 0) > 0
            missed_entry = {
                "npc_id": nid, "type": npc["type"],
                "dist": npc["dist"], "rel_fwd": npc["rel_fwd"],
                "rel_right": npc["rel_right"],
                "pts_on_gt": raw.get("pts", 0),
                "pts_near_gt": raw.get("pts_near", 0),
                "has_raw_points": has_pts,
            }
            missed_list.append(missed_entry)

            # 更新统计 (每帧每个NPC只计一次)
            ns = self.npc_stats[nid]
            ns["frames"] += 1
            ns["missed"] += 1
            if has_pts:
                ns["missed_with_pts"] += 1
            else:
                ns["missed_no_pts"] += 1
            if raw:
                ns["pts_on_npc_list"].append(raw.get("pts", 0))

            reason = "有点云但没检出" if has_pts else "无点云"
            self.log(f"[MISS] npc_id={nid} type={npc['type']} "
                     f"dist_ego={npc['dist']:.2f} "
                     f"rel_fwd={npc['rel_fwd']:.2f} rel_right={npc['rel_right']:.2f} "
                     f"pts_on_gt_bbox={raw.get('pts',0)} pts_near_gt={raw.get('pts_near',0)} "
                     f"原因={reason}")

        # ================================================================
        # 日志: [MATCH] 帧匹配摘要
        # ================================================================
        n_npc = len(carla_npcs)
        n_det = len(detected_npc_ids)
        n_miss = len(missed_list)
        missed_with = sum(1 for m in missed_list if m["has_raw_points"])
        missed_without = sum(1 for m in missed_list if not m["has_raw_points"])
        n_fp = sum(1 for o in obstacles if o["matched_npc"] is None)

        self.log(f"[MATCH] frame={self.frame_no} "
                 f"total_npc={n_npc} detected={n_det} missed={n_miss} "
                 f"missed_with_pts={missed_with} missed_no_pts={missed_without} "
                 f"false_positive={n_fp}")

        # 实时终端显示摘要
        print(f"[帧{self.frame_no:>4}] PC={n_total_pts:>5}点 "
              f"NPC={n_npc} 检测={len(obstacles)} "
              f"匹配={n_det}/{n_npc} 漏检={n_miss}(有点云{missed_with}) "
              f"误报={n_fp} dt_pc={dt_pc_ms:.0f}ms")

        # 有意义的ALERT
        for m in missed_list:
            if m["dist"] < 30 and m["has_raw_points"] and m["pts_on_gt"] >= 3:
                print(f"  ⚠ NPC{m['npc_id']}({m['type']}) d={m['dist']:.1f}m "
                      f"原始点云有{m['pts_on_gt']}点但Apollo没检出 "
                      f"方位=({m['rel_fwd']:+.1f},{m['rel_right']:+.1f})m")

    # ============================================================
    # 汇总分析 (跑完后输出)
    # ============================================================
    def generate_report(self):
        self.log("")
        self.log("=" * 80)
        self.log("[SUMMARY] 汇总分析")
        self.log("=" * 80)

        elapsed = time.time() - self.start_time
        self.log(f"[SUMMARY] 运行时间={elapsed:.0f}s frame_count={self.frame_no}")

        # 全局漏检统计
        total_det = sum(s["detected"] for s in self.npc_stats.values())
        total_miss = sum(s["missed"] for s in self.npc_stats.values())
        total_frames = sum(s["frames"] for s in self.npc_stats.values())
        self.log(f"[SUMMARY] 总NPC-帧记录={total_frames} "
                 f"检测成功={total_det}({total_det*100//max(total_frames,1)}%) "
                 f"漏检={total_miss}({total_miss*100//max(total_frames,1)}%)")

        # 点云密度综合
        all_pts = []
        for r in self.npc_stats.values():
            all_pts.extend(r["pts_on_npc_list"])
        if all_pts:
            avg_pts = statistics.mean(all_pts)
            med_pts = statistics.median(all_pts)
            zero_pct = sum(1 for v in all_pts if v == 0) * 100 // len(all_pts)
            self.log(f"[SUMMARY] 原始点云打在GT-bbox内: "
                     f"avg={avg_pts:.2f} med={med_pts:.0f} zero_pct={zero_pct}% "
                     f"samples={len(all_pts)}")

        # 分类精度
        type_ok = sum(s["type_ok"] for s in self.npc_stats.values())
        type_bad = sum(s["type_bad"] for s in self.npc_stats.values())
        if type_ok + type_bad > 0:
            self.log(f"[SUMMARY] 分类精度: 正确={type_ok}({type_ok*100//max(type_ok+type_bad,1)}%) "
                     f"错误={type_bad}({type_bad*100//max(type_ok+type_bad,1)}%)")

        # 置信度 vs 点数
        all_conf = []
        for s in self.npc_stats.values():
            all_conf.extend(s["confs"])
        if all_conf:
            self.log(f"[SUMMARY] 置信度: avg={statistics.mean(all_conf):.3f} "
                     f"med={statistics.median(all_conf):.3f} samples={len(all_conf)}")

        # tracking_time分布
        all_tt = []
        for s in self.npc_stats.values():
            all_tt.extend(s["tracking_times"])
        if all_tt:
            tt_short = sum(1 for t in all_tt if t < 1.0)
            self.log(f"[SUMMARY] tracking_time: "
                     f"avg={statistics.mean(all_tt):.2f}s "
                     f"med={statistics.median(all_tt):.2f}s "
                     f"<1s占比={tt_short*100//len(all_tt)}% "
                     f"({tt_short}/{len(all_tt)})")

        # 有点云但漏检的整体占比
        total_missed_with = sum(s["missed_with_pts"] for s in self.npc_stats.values())
        total_missed = sum(s["missed"] for s in self.npc_stats.values())

        # 根因判定
        self.log("")
        self.log("[ROOT_CAUSE] 根因判定:")
        if all_pts:
            avg_pts = statistics.mean(all_pts)
            if total_missed > 0 and total_missed_with > total_missed * 0.3:
                self.log(f"[ROOT_CAUSE] 🔴 漏检中{total_missed_with}/{total_missed}"
                         f"发生在有点云的情况下 — Apollo处理环节有问题")
            if avg_pts < 10:
                self.log(f"[ROOT_CAUSE] 🔴 平均每目标仅{avg_pts:.1f}个原始点 — "
                         f"点云密度是检测不稳定的主要根因")
            elif avg_pts < 30:
                self.log(f"[ROOT_CAUSE] 🟡 平均每目标{avg_pts:.1f}个原始点 — "
                         f"接近但不充足, 建议增大points_per_second")
            else:
                self.log(f"[ROOT_CAUSE] 🟢 平均每目标{avg_pts:.1f}个原始点 — "
                         f"点云充足, 问题在Apollo处理环节")

        self.log("")
        self.log("=" * 80)
        self.log("[SUMMARY_END]")

    # ============================================================
    # 主循环
    # ============================================================
    def run(self):
        # 打开日志
        self.log_fp = open(LOG_FILE, "w", encoding="utf-8")

        # 写配置头
        self.log("=" * 80)
        self.log(f"[CONFIG] 综合数据采集 v1 - {TIMESTAMP}")
        self.log(f"[CONFIG] CARLA: {self.carla_host}:{self.carla_port} Town={self.town}")
        self.log(f"[CONFIG] 外参: t=({self.extr_t[0]:.3f},{self.extr_t[1]:.3f},{self.extr_t[2]:.3f})")
        self.log(f"[CONFIG] CARLA可用: {HAS_CARLA}")
        self.log(f"[CONFIG] 话题: PC={LIDAR_TOPIC}")
        self.log(f"[CONFIG] 话题: OBS={OBSTACLE_TOPIC}")
        self.log(f"[CONFIG] 话题: LOC={LOCALIZATION_TOPIC}")
        self.log(f"[CONFIG] 外参文件: {EXTRINSICS_PATH}")
        self.log("=" * 80)
        self.log("")

        # 启动CARLA线程
        if HAS_CARLA:
            carla_thread = threading.Thread(target=self.carla_thread_func, daemon=True)
            carla_thread.start()
        else:
            self.log("[CONFIG] CARLA Python API不可用, 无Ground Truth数据")
            print("[INFO] CARLA Python API不可用, 无Ground Truth数据")

        time.sleep(2)
        self.log(f"[CONFIG] CARLA已连接: {self.carla_connected}")

        # 启动Cyber
        cyber.init("collect_all_data")
        node = cyber.Node("collect_all_data")
        node.create_reader(LIDAR_TOPIC, PointCloud, self.on_pointcloud)
        node.create_reader(OBSTACLE_TOPIC, PerceptionObstacles, self.on_obstacles)
        node.create_reader(LOCALIZATION_TOPIC, LocalizationEstimate, self.on_localization)

        print(f"\n🚀 采集启动, 日志: {LOG_FILE}")
        print(f"   按 Ctrl+C 停止\n")

        deadline = time.time() + 600
        while self.running and time.time() < deadline and not cyber.is_shutdown():
            time.sleep(0.1)

        cyber.shutdown()
        self.running = False
        time.sleep(1)

        # 汇总
        self.generate_report()
        self.log_fp.close()
        print(f"\n✅ 完成, 日志: {LOG_FILE}")
        print(f"   包含: 配置头 + 每帧全量数据(GT/点云/感知/匹配) + 汇总")


if __name__ == "__main__":
    dc = DataCollector()
    dc.run()
