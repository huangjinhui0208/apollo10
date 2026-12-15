#!/usr/bin/env python3
"""
感知诊断工具 v3 —— 全量记录 + 多维度分析 + 点云统计 + 关联分析

v2 → v3 新增:
  - 订阅点云话题 /apollo/sensor/velodyne64/compensator/PointCloud2
  - 每帧记录: 点数, x/y/z范围, 地面高度估计, 强度分布
  - 障碍物详细分析: sub_type, 置信度分布, tracking_time生存分析
  - 距离分桶统计: VEHICLE box尺寸随距离变化
  - 点云密度与检测质量的关联分析

用法（在 Orin 容器内）:
  cd /apollo_workspace
  export PYTHONPATH=/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python/cyber/python:/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python:$PYTHONPATH
  python3 modules/carla_apollo10.0_bridge/carla_bridge/tools/diagnose_perception_v3.py

日志输出到:  diagnose_perception_v3_YYYYMMDD_HHMMSS.log
"""

import sys, signal, math, os, time, collections, statistics
from datetime import datetime

# ============================================================
# 路径配置 (Orin AEM 环境)
# ============================================================
for p in ["/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python/cyber/python",
          "/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python"]:
    if p not in sys.path:
        sys.path.insert(0, p)

try:
    import cyber_py3.cyber as cyber
    from modules.common_msgs.perception_msgs.perception_obstacle_pb2 import PerceptionObstacles
    from modules.common_msgs.sensor_msgs.pointcloud_pb2 import PointCloud
except ImportError as e:
    print(f"[ERROR] {e}")
    print("请确认在容器内运行, 且 PYTHONPATH 配置正确")
    sys.exit(1)

# ============================================================
# 可调参数
# ============================================================
BOX_DEFORM_THRESHOLD = 0.2   # box 尺寸变化 >20% 记为变形事件
POS_JUMP_THRESHOLD = 5.0     # 位置跳变 >5m 记为异常
MAX_OBSERVE_SECONDS = 600    # 最长运行时间
PC_SAMPLE_INTERVAL = 1       # 点云每 N 帧记录一次详细统计 (1=每帧)
# ============================================================

TYPE_NAMES = {
    0: "UNKNOWN", 1: "UNKNOWN_MOVABLE", 2: "UNKNOWN_UNMOVABLE",
    3: "PEDESTRIAN", 4: "BICYCLE", 5: "VEHICLE",
}

SUB_TYPE_NAMES = {
    0: "ST_UNKNOWN", 1: "ST_UNKNOWN_MOVABLE", 2: "ST_UNKNOWN_UNMOVABLE",
    3: "ST_CAR", 4: "ST_VAN", 5: "ST_TRUCK", 6: "ST_BUS",
    7: "ST_CYCLIST", 8: "ST_MOTORCYCLIST", 9: "ST_TRICYCLIST",
    10: "ST_PEDESTRIAN", 11: "ST_TRAFFICCONE", 12: "ST_SMALLMOT",
    13: "ST_BIGMOT", 14: "ST_NONMOT",
}

LIDAR_TOPIC = "/apollo/sensor/velodyne64/compensator/PointCloud2"
OBSTACLE_TOPIC = "/apollo/perception/obstacles"

LOG_DIR = os.path.dirname(os.path.abspath(__file__))
TIMESTAMP = datetime.now().strftime("%Y%m%d_%H%M%S")
LOG_FILE = os.path.join(LOG_DIR, f"diagnose_perception_v3_{TIMESTAMP}.log")


def velocity_magnitude(vel):
    try:
        return math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
    except Exception:
        return -1


class PointCloudStats:
    """点云帧级统计"""
    __slots__ = ("frame", "ts", "n_points", "x_min", "x_max", "y_min", "y_max",
                 "z_min", "z_max", "intensity_mean", "z_mean", "z_within_10m_mean",
                 "n_points_nonzero_intensity")
    def __init__(self, frame, ts, points):
        self.frame = frame
        self.ts = ts
        self.n_points = len(points)
        if not points:
            self.x_min = self.x_max = self.y_min = self.y_max = 0
            self.z_min = self.z_max = 0
            self.intensity_mean = 0
            self.z_mean = 0
            self.z_within_10m_mean = 0
            self.n_points_nonzero_intensity = 0
            return

        xs = [p.x for p in points]
        ys = [p.y for p in points]
        zs = [p.z for p in points]
        intensities = [p.intensity for p in points]

        self.x_min = min(xs)
        self.x_max = max(xs)
        self.y_min = min(ys)
        self.y_max = max(ys)
        self.z_min = min(zs)
        self.z_max = max(zs)
        self.intensity_mean = statistics.mean(intensities) if intensities else 0
        self.z_mean = statistics.mean(zs) if zs else 0
        self.n_points_nonzero_intensity = sum(1 for i in intensities if i > 0)

        # 以 ego 为中心半径 10m 内的点的平均 z (地面高度估计)
        near_zs = [p.z for p in points if math.hypot(p.x, p.y) < 10.0]
        self.z_within_10m_mean = statistics.mean(near_zs) if len(near_zs) > 10 else self.z_mean

    def __str__(self):
        return (f"PC[{self.frame}] ts={self.ts:.3f} "
                f"pts={self.n_points} "
                f"x=[{self.x_min:.2f},{self.x_max:.2f}] "
                f"y=[{self.y_min:.2f},{self.y_max:.2f}] "
                f"z=[{self.z_min:.2f},{self.z_max:.2f}] "
                f"z_mean={self.z_mean:.2f} "
                f"z_10m_mean={self.z_within_10m_mean:.2f} "
                f"int_mean={self.intensity_mean:.1f}")


class Diagnoser:
    def __init__(self):
        self.frame = 0
        self.tracks = {}  # {oid: [record_dict]}
        self.pc_history = []  # [PointCloudStats]
        self.pc_frame_counter = 0
        self.pc_latest = None  # 最近一帧点云统计
        self.running = True
        self.log_fp = None
        self.start_time = time.time()
        signal.signal(signal.SIGINT, lambda *a: setattr(self, 'running', False))

    def log(self, msg, also_print=True):
        if self.log_fp:
            self.log_fp.write(msg + "\n")
        if also_print:
            print(msg)

    def on_pointcloud(self, data):
        """收到一帧点云, 记录统计信息"""
        if not self.running:
            return
        self.pc_frame_counter += 1
        ts = data.header.timestamp_sec if data.header.HasField("timestamp_sec") else 0

        # 仅记录有点的点云 (point 字段是 repeated)
        points = list(data.point)
        self.pc_latest = PointCloudStats(self.pc_frame_counter, ts, points)
        self.pc_history.append(self.pc_latest)

        # 打印点云统计摘要
        self.log(f"[PC {self.pc_frame_counter:>4}] {self.pc_latest}", also_print=(self.pc_frame_counter % 10 == 0))

    def on_obstacles(self, data):
        """收到一帧感知数据, 记录所有障碍物（不过滤任何目标）"""
        if not self.running:
            return
        self.frame += 1
        ts = data.header.timestamp_sec if data.header.HasField("timestamp_sec") else 0
        obs_count = len(data.perception_obstacle)

        pc_info = ""
        if self.pc_latest and abs(self.pc_latest.ts - ts) < 0.5:
            pc_info = f" | PC_pts={self.pc_latest.n_points}"

        self.log(f"[FRAME {self.frame:>4}] ts={ts:.3f} count={obs_count}{pc_info}", also_print=False)

        for obj in data.perception_obstacle:
            oid = obj.id
            x, y, z = obj.position.x, obj.position.y, obj.position.z
            dist = math.hypot(x, y)

            otype = TYPE_NAMES.get(obj.type, f"TYPE_{obj.type}")
            sub_type = SUB_TYPE_NAMES.get(obj.sub_type, f"SUB_{obj.sub_type}") if obj.HasField("sub_type") else "-"
            length = obj.length if obj.HasField("length") else 0
            width = obj.width if obj.HasField("width") else 0
            height = obj.height if obj.HasField("height") else 0
            theta = obj.theta
            vel_mag = velocity_magnitude(obj.velocity)
            confidence = obj.confidence if obj.HasField("confidence") else -1
            tracking_time = obj.tracking_time if obj.HasField("tracking_time") else -1

            record = {
                "frame": self.frame,
                "ts": ts,
                "type": otype,
                "sub_type": sub_type,
                "x": round(x, 2), "y": round(y, 2), "z": round(z, 2),
                "dist": round(dist, 2),
                "length": round(length, 2), "width": round(width, 2), "height": round(height, 2),
                "theta": round(theta, 4), "vel": round(vel_mag, 2),
                "conf": round(confidence, 4) if confidence >= 0 else -1,
                "tracking_time": round(tracking_time, 3) if tracking_time >= 0 else -1,
            }

            if oid not in self.tracks:
                self.tracks[oid] = []
                self.tracks[oid].append(record)
                event_str = "[NEW]"
            else:
                prev = self.tracks[oid][-1]
                self.tracks[oid].append(record)
                event_str = self._compare(prev, record)

            log_line = (
                f"  ID={oid:<4} | {otype:<10} | sub={sub_type:<12} "
                f"pos=({x:>8.2f},{y:>8.2f},{z:>6.2f}) dist={dist:>6.2f}m "
                f"box=({length:>5.2f},{width:>5.2f},{height:>5.2f}) "
                f"theta={theta:>6.2f} vel={vel_mag:>5.2f} "
                f"conf={confidence if confidence>=0 else -1:>5.2f} "
                f"tt={tracking_time:.2f}"
            )
            if event_str:
                log_line += f" | {event_str}"
            self.log(log_line, also_print=(event_str not in ("[NEW]", "")))

    def _compare(self, prev, cur):
        events = []

        # 帧间隔 (检测丢失)
        gap = cur["frame"] - prev["frame"] - 1
        if gap > 0:
            events.append(f"GAP={gap}")

        # 类别跳变
        if prev["type"] != cur["type"]:
            events.append(f"TYPE:{prev['type']}→{cur['type']}")

        # 位置跳变
        dx = cur["x"] - prev["x"]
        dy = cur["y"] - prev["y"]
        dist = math.hypot(dx, dy)
        if dist > POS_JUMP_THRESHOLD:
            events.append(f"POS_JUMP:{dist:.2f}m")

        # box 尺寸变形 (长宽)
        lr = abs(cur["length"] - prev["length"]) / max(prev["length"], 0.01) if prev["length"] > 0 else 0
        wr = abs(cur["width"] - prev["width"]) / max(prev["width"], 0.01) if prev["width"] > 0 else 0
        hr = abs(cur["height"] - prev["height"]) / max(prev["height"], 0.01) if prev["height"] > 0 else 0
        if lr > BOX_DEFORM_THRESHOLD or wr > BOX_DEFORM_THRESHOLD or hr > BOX_DEFORM_THRESHOLD:
            events.append(f"BOX_DEFORM L{prev['length']:.1f}→{cur['length']:.1f} W{prev['width']:.1f}→{cur['width']:.1f}")

        # sub_type 跳变
        if prev.get("sub_type") != cur.get("sub_type"):
            events.append(f"SUB:{prev.get('sub_type')}→{cur.get('sub_type')}")

        # tracking_time 重置 (track 被杀重建)
        if cur["tracking_time"] >= 0 and prev["tracking_time"] >= 0:
            if cur["tracking_time"] < prev["tracking_time"]:
                events.append("TRACK_RESET")

        return " | ".join(events)

    def generate_report(self):
        lines = []
        lines.append(f"\n{'='*90}")
        lines.append(f"诊 断 汇 总 v3 ({TIMESTAMP})")
        lines.append("=" * 90)

        if not self.tracks:
            lines.append("⚠ 未收到任何障碍物数据")
            for l in lines:
                self.log(l)
            return

        elapsed = time.time() - self.start_time
        lines.append(f"运行时间: {elapsed:.0f}s  | 总帧数: {self.frame}  | 帧率: {self.frame/max(elapsed,1):.2f}Hz")
        lines.append(f"点云帧总数: {len(self.pc_history)} (记录间隔: 每帧)")
        lines.append(f"障碍物ID总数: {len(self.tracks)}")
        lines.append(f"阈值: BOX_DEFORM>{BOX_DEFORM_THRESHOLD*100:.0f}%  POS_JUMP>{POS_JUMP_THRESHOLD:.0f}m")
        lines.append("")

        # ---- 1. 点云统计总览 ----
        if self.pc_history:
            lines.append("─" * 60)
            lines.append("点云统计总览:")
            pts_per_frame = [p.n_points for p in self.pc_history]
            z_means = [p.z_within_10m_mean for p in self.pc_history]
            lines.append(f"  点数/帧: min={min(pts_per_frame)} max={max(pts_per_frame)} "
                         f"avg={statistics.mean(pts_per_frame):.0f} "
                         f"median={statistics.median(pts_per_frame):.0f}")
            lines.append(f"  最近10m平均z(地面高度): min={min(z_means):.3f} max={max(z_means):.3f} "
                         f"avg={statistics.mean(z_means):.3f}")
            # 点云帧率
            if len(self.pc_history) > 1:
                pc_dt = self.pc_history[-1].ts - self.pc_history[0].ts
                if pc_dt > 0:
                    lines.append(f"  点云帧率: {len(self.pc_history)/pc_dt:.1f}Hz")
            lines.append("")

        # ---- 2. 点云稀疏度与检测数的关联 ----
        if self.pc_history and self.tracks:
            lines.append("─" * 60)
            lines.append("点云密度 vs 检测数 (每10秒聚合):")
            # 按时间窗口聚合
            window = 10.0
            pc_by_window = {}
            for pc in self.pc_history:
                w = int(pc.ts / window)
                if w not in pc_by_window:
                    pc_by_window[w] = {"pc_frames": 0, "total_pts": 0, "min_pts": float('inf')}
                pc_by_window[w]["pc_frames"] += 1
                pc_by_window[w]["total_pts"] += pc.n_points
                pc_by_window[w]["min_pts"] = min(pc_by_window[w]["min_pts"], pc.n_points)

            obs_by_window = {}
            for oid, hist in self.tracks.items():
                for r in hist:
                    w = int(r["ts"] / window)
                    if w not in obs_by_window:
                        obs_by_window[w] = set()
                    obs_by_window[w].add(oid)

            lines.append(f"{'时间窗(s)':>10} {'PC_帧数':>8} {'平均点数':>10} {'最小点数':>10} {'唯一障碍ID':>10}")
            all_windows = sorted(set(list(pc_by_window.keys()) + list(obs_by_window.keys())))
            for w in all_windows:
                pc_avg = pc_by_window[w]["total_pts"] // pc_by_window[w]["pc_frames"] if w in pc_by_window else 0
                pc_min = pc_by_window[w]["min_pts"] if w in pc_by_window else 0
                pc_frames = pc_by_window[w]["pc_frames"] if w in pc_by_window else 0
                n_obs = len(obs_by_window[w]) if w in obs_by_window else 0
                lines.append(f"  {w*window:>6.0f}-{(w+1)*window:<6.0f} {pc_frames:>8} {pc_avg:>10} {pc_min:>10} {n_obs:>10}")
            lines.append("")

        # ---- 3. 按距离分桶统计 VEHICLE 检测 ----
        vehicle_by_dist = {}
        for oid, hist in self.tracks.items():
            for r in hist:
                if r["type"] == "VEHICLE":
                    bucket = int(r["dist"] / 10) * 10
                    if bucket not in vehicle_by_dist:
                        vehicle_by_dist[bucket] = []
                    vehicle_by_dist[bucket].append(r)

        if vehicle_by_dist:
            lines.append("─" * 60)
            lines.append("VEHICLE 检测按距离分桶:")
            lines.append(f"{'距离段':>10} {'样本数':>8} {'平均长度':>10} {'平均宽度':>10} {'平均z':>10} {'平均conf':>10}")
            lines.append(f"{'─'*60}")
            for bucket in sorted(vehicle_by_dist.keys()):
                rs = vehicle_by_dist[bucket]
                avg_l = sum(r["length"] for r in rs) / len(rs)
                avg_w = sum(r["width"] for r in rs) / len(rs)
                avg_z = sum(r["z"] for r in rs) / len(rs)
                avg_c = sum(r["conf"] for r in rs) / len(rs)
                lines.append(f"  {bucket:>4}-{bucket+9:<4}m {len(rs):>8} {avg_l:>10.2f} {avg_w:>10.2f} {avg_z:>10.2f} {avg_c:>10.2f}")
            lines.append("")

        # ---- 4. 按sub_type统计 ----
        sub_type_counts = {}
        for oid, hist in self.tracks.items():
            first = hist[0]
            st = first.get("sub_type", "-")
            sub_type_counts[st] = sub_type_counts.get(st, 0) + 1
        if sub_type_counts:
            lines.append("─" * 60)
            lines.append("障碍物 sub_type 分布:")
            lines.append(f"{'sub_type':<20} {'ID数':>6}")
            for st, cnt in sorted(sub_type_counts.items(), key=lambda kv: -kv[1]):
                lines.append(f"  {st:<20} {cnt:>6}")
            lines.append("")

        # ---- 5. 多维度统计 ----
        stats = {"type_jump": {"cnt": 0, "ids": []}, "track_loss": {"cnt": 0, "ids": []},
                 "box_deform": {"cnt": 0, "ids": []}, "pos_jump": {"cnt": 0, "ids": []},
                 "track_reset": {"cnt": 0, "ids": []}, "sub_jump": {"cnt": 0, "ids": []},
                 "stable": 0}
        box_cv = {}
        all_confidences = []

        for oid, hist in self.tracks.items():
            if len(hist) < 2:
                stats["stable"] += 1
                continue
            flags = set()
            lengths = [r["length"] for r in hist if r["length"] > 0]
            widths = [r["width"] for r in hist if r["width"] > 0]
            all_confidences.extend(r["conf"] for r in hist if r["conf"] > 0)

            # 变异系数
            if len(lengths) > 2:
                ml = sum(lengths)/len(lengths)
                cv_l = math.sqrt(sum((v-ml)**2 for v in lengths)/len(lengths))/max(ml,0.01)
            else:
                cv_l = 0
            if len(widths) > 2:
                mw = sum(widths)/len(widths)
                cv_w = math.sqrt(sum((v-mw)**2 for v in widths)/len(widths))/max(mw,0.01)
            else:
                cv_w = 0
            box_cv[oid] = {"lcv": round(cv_l,4), "wcv": round(cv_w,4)}

            for i in range(1, len(hist)):
                p, c = hist[i-1], hist[i]
                if p["type"] != c["type"]: flags.add("type_jump")
                if p.get("sub_type") != c.get("sub_type"): flags.add("sub_jump")
                if c["frame"] - p["frame"] - 1 > 0: flags.add("track_loss")
                lr = abs(c["length"]-p["length"])/max(p["length"],0.01) if p["length"]>0 else 0
                wr = abs(c["width"]-p["width"])/max(p["width"],0.01) if p["width"]>0 else 0
                if lr>BOX_DEFORM_THRESHOLD or wr>BOX_DEFORM_THRESHOLD: flags.add("box_deform")
                if math.hypot(c["x"]-p["x"],c["y"]-p["y"])>POS_JUMP_THRESHOLD: flags.add("pos_jump")
                if c["tracking_time"]>=0 and p["tracking_time"]>=0 and c["tracking_time"]<p["tracking_time"]:
                    flags.add("track_reset")

            if "type_jump" in flags: stats["type_jump"]["cnt"]+=1; stats["type_jump"]["ids"].append(str(oid))
            if "sub_jump" in flags: stats["sub_jump"]["cnt"]+=1; stats["sub_jump"]["ids"].append(str(oid))
            if "track_loss" in flags: stats["track_loss"]["cnt"]+=1; stats["track_loss"]["ids"].append(str(oid))
            if "box_deform" in flags: stats["box_deform"]["cnt"]+=1; stats["box_deform"]["ids"].append(str(oid))
            if "pos_jump" in flags: stats["pos_jump"]["cnt"]+=1; stats["pos_jump"]["ids"].append(str(oid))
            if "track_reset" in flags: stats["track_reset"]["cnt"]+=1; stats["track_reset"]["ids"].append(str(oid))
            if not flags: stats["stable"]+=1

        t = len(self.tracks)
        lines.append(f"{'指标':<25} {'数量':>6} {'占比':>5}")
        lines.append(f"{'─'*40}")
        lines.append(f"{'稳定':<25} {stats['stable']:>6} {stats['stable']*100//max(t,1):>4}%")
        lines.append(f"{'分类跳变(type)':<25} {stats['type_jump']['cnt']:>6} {stats['type_jump']['cnt']*100//max(t,1):>4}%  ID:{stats['type_jump']['ids']}")
        lines.append(f"{'子类跳变(sub_type)':<25} {stats['sub_jump']['cnt']:>6} {stats['sub_jump']['cnt']*100//max(t,1):>4}%  ID:{stats['sub_jump']['ids']}")
        lines.append(f"{'检测丢失(track被杀)':<25} {stats['track_loss']['cnt']:>6} {stats['track_loss']['cnt']*100//max(t,1):>4}%  ID:{stats['track_loss']['ids']}")
        lines.append(f"{'框变形(box抖动)':<25} {stats['box_deform']['cnt']:>6} {stats['box_deform']['cnt']*100//max(t,1):>4}%  ID:{stats['box_deform']['ids']}")
        lines.append(f"{'位置跳变':<25} {stats['pos_jump']['cnt']:>6} {stats['pos_jump']['cnt']*100//max(t,1):>4}%  ID:{stats['pos_jump']['ids']}")
        lines.append(f"{'tracking_time重置':<25} {stats['track_reset']['cnt']:>6} {stats['track_reset']['cnt']*100//max(t,1):>4}%  ID:{stats['track_reset']['ids']}")

        # ---- 置信度分布 ----
        if all_confidences:
            lines.append(f"\n{'─'*60}")
            lines.append(f"置信度分布 (共 {len(all_confidences)} 个样本):")
            if all_confidences:
                bins = [0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0]
                lines.append(f"{'范围':>10} {'数量':>8} {'占比':>8}")
                for i in range(len(bins)-1):
                    cnt = sum(1 for c in all_confidences if bins[i] <= c < bins[i+1])
                    if cnt > 0:
                        lines.append(f"  {bins[i]:.1f}-{bins[i+1]:.1f} {cnt:>8} {cnt*100//len(all_confidences):>7}%")
                lines.append(f"  平均置信度: {statistics.mean(all_confidences):.4f}")
            lines.append("")

        # ---- 框抖动 CV top10 ----
        if box_cv:
            lines.append(f"{'─'*60}")
            lines.append("框抖动量化 (变异系数CV top10):")
            lines.append(f"{'ID':<6} {'Length_CV':<12} {'Width_CV':<12} {'帧数':<8} {'类型':<12}")
            for oid, cv in sorted(box_cv.items(), key=lambda kv: kv[1]["lcv"]+kv[1]["wcv"], reverse=True)[:10]:
                hist = self.tracks[oid]
                t0 = hist[0]["type"] if hist else "?"
                lines.append(f"ID{oid:<4} {cv['lcv']:<12.4f} {cv['wcv']:<12.4f} {len(hist):<8} {t0:<12}")

        # ---- 6. 点云稀疏 vs 跳变/丢失关联 ----
        if self.pc_history and self.tracks:
            lines.append(f"\n{'─'*60}")
            lines.append("点云稀疏时段与检测质量关联:")
            # 找出点云最稀疏的5个时段 (取每段连续帧)
            sparse_windows = sorted([(p.n_points, p.ts) for p in self.pc_history])[:5]
            if sparse_windows[0][0] < 5000:
                lines.append("  发现点云稀疏帧 (点数<5000):")
                for pts, ts in sparse_windows:
                    lines.append(f"    ts={ts:.3f} pts={pts}")
                lines.append("  这些时间段内, 请检查上方的障碍物日志是否存在异常事件。")
            else:
                lines.append(f"  最低点云帧点数: {sparse_windows[0][0]} — 未发现明显稀疏。")
            lines.append("")

        # ---- 主要问题判定 ----
        lines.append(f"{'─'*60}")
        scores = {
            "检测丢失": stats["track_loss"]["cnt"],
            "分类/子类跳变": stats["type_jump"]["cnt"] + stats["sub_jump"]["cnt"],
            "框回归不稳定": stats["box_deform"]["cnt"] + stats["pos_jump"]["cnt"],
        }
        primary = max(scores, key=scores.get)
        if scores[primary] == 0:
            lines.append("结论: ✅ 感知基本稳定")
        else:
            lines.append(f"结论: 🔴 主要问题是「{primary}」(影响{scores[primary]}/{t}个障碍物)")

        # ---- 建议 ----
        lines.append(f"\n{'─'*60}")
        lines.append("诊断建议:")

        # 点云不足
        if self.pc_history:
            avg_pts = statistics.mean([p.n_points for p in self.pc_history])
            if avg_pts < 5000:
                lines.append("  ⚠ 点云密度极低(%d点/帧) — 远低于实际路测(10-20万点)" % avg_pts)
                lines.append("    建议: ①增加bridge每帧采集的点数 ②降低降采样voxel大小")
            elif avg_pts < 20000:
                lines.append("  ℹ 点云密度较低(%d点/帧), 可能影响远距离检测" % avg_pts)

        # 丢失频繁
        if stats["track_loss"]["cnt"] > 0:
            lines.append("  ⚠ 检测丢失频繁 — track反复被杀重建")
            lines.append("    建议: ①增大mlf_engine.pb.txt的reserved_invisible_time(当前0.3→1.0) "
                         "②降低score_threshold进一步捕获低置信度检测")

        # box抖动
        if stats["box_deform"]["cnt"] > 0:
            lines.append("  ⚠ Box抖动严重 — 帧间回归不稳定")
            lines.append("    建议: ①打开enable_fuse_frames=True (时序融合稳定box) "
                         "②检查CenterPoint模型是否适配该LiDAR线数")

        # 分类跳变
        if stats["type_jump"]["cnt"] > 0:
            lines.append("  ⚠ 分类跳变 — VEHICLE↔BICYCLE等")
            lines.append("    建议: ①检查模型分类阈值 ②启用type_classifiers的时序滤波")

        lines.append("")

        # ---- 每个 ID 完整序列 ----
        lines.append(f"{'='*90}")
        lines.append("完整跟踪序列")
        lines.append("=" * 90)
        for oid in sorted(self.tracks.keys()):
            hist = self.tracks[oid]
            types_seq = []
            sub_seq = []
            for r in hist:
                if not types_seq or types_seq[-1] != r["type"]:
                    types_seq.append(r["type"])
                if not sub_seq or sub_seq[-1] != r.get("sub_type", "-"):
                    sub_seq.append(r.get("sub_type", "-"))
            lines.append(f"\nID {oid}: {len(hist)}帧  {hist[0]['dist']:.0f}-{hist[-1]['dist']:.0f}m  "
                         f"类别:{'→'.join(types_seq)}  sub:{'→'.join(sub_seq)}")
            for r in hist:
                lines.append(
                    f"  帧{r['frame']:>4} | {r['type']:<10}"
                    f" ({r['x']:>7.2f},{r['y']:>7.2f},{r['z']:>5.2f}) d={r['dist']:>5.1f}m"
                    f" box({r['length']:.2f},{r['width']:.2f},{r['height']:.2f})"
                    f" θ={r['theta']:.2f} v={r['vel']:.2f} c={r['conf']:.2f} tt={r['tracking_time']:.2f}"
                )

        for line in lines:
            self.log(line)

    def run(self):
        self.log_fp = open(LOG_FILE, "w", encoding="utf-8")
        self.log(f"感知诊断日志 v3 - {TIMESTAMP}")
        self.log(f"障碍物话题: {OBSTACLE_TOPIC}")
        self.log(f"点云话题:   {LIDAR_TOPIC}")
        self.log(f"注意: 本版本同时监听点云和障碍物, 进行关联分析")
        self.log("")

        cyber.init("perception_diagnose_v3")
        node = cyber.Node("perception_diagnose_v3")

        # 订阅点云
        node.create_reader(LIDAR_TOPIC, PointCloud, self.on_pointcloud)
        # 订阅障碍物
        node.create_reader(OBSTACLE_TOPIC, PerceptionObstacles, self.on_obstacles)

        print(f"🚀 诊断v3启动, 日志: {LOG_FILE}")
        print(f"   监听: {LIDAR_TOPIC}")
        print(f"   监听: {OBSTACLE_TOPIC}")
        print(f"   同时记录点云统计和障碍物检测, 进行关联分析")
        print(f"   按 Ctrl+C 停止并输出报告\n")

        deadline = time.time() + MAX_OBSERVE_SECONDS
        while self.running and time.time() < deadline and not cyber.is_shutdown():
            time.sleep(0.1)

        cyber.shutdown()
        self.generate_report()
        if self.log_fp:
            self.log_fp.close()
        print(f"\n✅ 完成, 日志: {LOG_FILE}")


if __name__ == "__main__":
    d = Diagnoser()
    d.run()
