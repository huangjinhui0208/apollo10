#!/usr/bin/env python3
"""
感知诊断工具 —— 全量记录 + 多维度分析

v2: 移除 ego 过滤逻辑, 记录所有障碍物, 确保车前的 NPC 不被误过滤。

用法（在 Orin 容器内）:
  cd /apollo_workspace
  PYTHONPATH=/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python/cyber/python:/media/ssd/aem/envs/apollonew_dev/envroot/opt/apollo/neo/python:$PYTHONPATH \
  python3 modules/carla_apollo10.0_bridge/carla_bridge/diagnose_perception.py

日志输出在同目录:  diagnose_perception_YYYYMMDD_HHMMSS.log
运行中按 Ctrl+C 停止, 日志末尾自动追加诊断结论。
"""

import sys, signal, math, os, time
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
# ============================================================

TYPE_NAMES = {
    0: "UNKNOWN", 1: "UNKNOWN_MOVABLE", 2: "UNKNOWN_UNMOVABLE",
    3: "PEDESTRIAN", 4: "BICYCLE", 5: "VEHICLE",
}

LOG_DIR = os.path.dirname(os.path.abspath(__file__))
TIMESTAMP = datetime.now().strftime("%Y%m%d_%H%M%S")
LOG_FILE = os.path.join(LOG_DIR, f"diagnose_perception_{TIMESTAMP}.log")


def velocity_magnitude(vel):
    try:
        return math.sqrt(vel.x**2 + vel.y**2 + vel.z**2)
    except Exception:
        return -1


class Diagnoser:
    def __init__(self):
        self.frame = 0
        self.tracks = {}  # {oid: [record_dict]}
        self.running = True
        self.log_fp = None
        self.start_time = time.time()
        signal.signal(signal.SIGINT, lambda *a: setattr(self, 'running', False))

    def log(self, msg, also_print=True):
        if self.log_fp:
            self.log_fp.write(msg + "\n")
        if also_print:
            print(msg)

    def on_obstacles(self, data):
        """收到一帧感知数据, 记录所有障碍物（不过滤任何目标）"""
        if not self.running:
            return
        self.frame += 1
        ts = data.header.timestamp_sec if data.header.HasField("timestamp_sec") else 0
        obs_count = len(data.perception_obstacle)

        self.log(f"[FRAME {self.frame:>4}] ts={ts:.3f} count={obs_count}", also_print=False)

        for obj in data.perception_obstacle:
            oid = obj.id
            x, y, z = obj.position.x, obj.position.y, obj.position.z
            dist = math.hypot(x, y)  # 水平距离

            otype = TYPE_NAMES.get(obj.type, f"TYPE_{obj.type}")
            length = obj.length if obj.HasField("length") else 0
            width = obj.width if obj.HasField("width") else 0
            height = obj.height if obj.HasField("height") else 0
            theta = obj.theta
            vel_mag = velocity_magnitude(obj.velocity)
            confidence = obj.confidence if obj.HasField("confidence") else -1
            tracking_time = obj.tracking_time if obj.HasField("tracking_time") else -1

            record = {
                "frame": self.frame,
                "type": otype,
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
                f"  ID={oid:<4} | {otype:<10} "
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

        # box 尺寸变形
        lr = abs(cur["length"] - prev["length"]) / max(prev["length"], 0.01) if prev["length"] > 0 else 0
        wr = abs(cur["width"] - prev["width"]) / max(prev["width"], 0.01) if prev["width"] > 0 else 0
        hr = abs(cur["height"] - prev["height"]) / max(prev["height"], 0.01) if prev["height"] > 0 else 0
        if lr > BOX_DEFORM_THRESHOLD or wr > BOX_DEFORM_THRESHOLD or hr > BOX_DEFORM_THRESHOLD:
            events.append(f"BOX_DEFORM L{prev['length']:.1f}→{cur['length']:.1f} W{prev['width']:.1f}→{cur['width']:.1f}")

        # tracking_time 重置 (track 被杀重建)
        if cur["tracking_time"] >= 0 and prev["tracking_time"] >= 0:
            if cur["tracking_time"] < prev["tracking_time"]:
                events.append("TRACK_RESET")

        return " | ".join(events)

    def generate_report(self):
        lines = []
        lines.append(f"\n{'='*90}")
        lines.append(f"诊 断 汇 总  ({TIMESTAMP})")
        lines.append("=" * 90)

        if not self.tracks:
            lines.append("⚠ 未收到任何障碍物数据")
            for l in lines:
                self.log(l)
            return

        elapsed = time.time() - self.start_time
        lines.append(f"运行时间: {elapsed:.0f}s  | 总帧数: {self.frame}  | 帧率: {self.frame/max(elapsed,1):.2f}Hz")
        lines.append(f"障碍物ID总数: {len(self.tracks)}")
        lines.append(f"阈值: BOX_DEFORM>{BOX_DEFORM_THRESHOLD*100:.0f}%  POS_JUMP>{POS_JUMP_THRESHOLD:.0f}m")
        lines.append("")

        # ---- 按距离分桶统计 VEHICLE 检测 ----
        vehicle_by_dist = {}  # {distance_bucket: [records]}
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

        # ---- 多维度统计 ----
        stats = {"type_jump": {"cnt": 0, "ids": []}, "track_loss": {"cnt": 0, "ids": []},
                 "box_deform": {"cnt": 0, "ids": []}, "pos_jump": {"cnt": 0, "ids": []},
                 "track_reset": {"cnt": 0, "ids": []}, "stable": 0}
        box_cv = {}

        for oid, hist in self.tracks.items():
            if len(hist) < 2:
                stats["stable"] += 1
                continue
            flags = set()
            lengths = [r["length"] for r in hist if r["length"] > 0]
            widths = [r["width"] for r in hist if r["width"] > 0]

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
                if c["frame"] - p["frame"] - 1 > 0: flags.add("track_loss")
                lr = abs(c["length"]-p["length"])/max(p["length"],0.01) if p["length"]>0 else 0
                wr = abs(c["width"]-p["width"])/max(p["width"],0.01) if p["width"]>0 else 0
                if lr>BOX_DEFORM_THRESHOLD or wr>BOX_DEFORM_THRESHOLD: flags.add("box_deform")
                if math.hypot(c["x"]-p["x"],c["y"]-p["y"])>POS_JUMP_THRESHOLD: flags.add("pos_jump")
                if c["tracking_time"]>=0 and p["tracking_time"]>=0 and c["tracking_time"]<p["tracking_time"]:
                    flags.add("track_reset")

            if "type_jump" in flags: stats["type_jump"]["cnt"]+=1; stats["type_jump"]["ids"].append(str(oid))
            if "track_loss" in flags: stats["track_loss"]["cnt"]+=1; stats["track_loss"]["ids"].append(str(oid))
            if "box_deform" in flags: stats["box_deform"]["cnt"]+=1; stats["box_deform"]["ids"].append(str(oid))
            if "pos_jump" in flags: stats["pos_jump"]["cnt"]+=1; stats["pos_jump"]["ids"].append(str(oid))
            if "track_reset" in flags: stats["track_reset"]["cnt"]+=1; stats["track_reset"]["ids"].append(str(oid))
            if not flags: stats["stable"]+=1

        t = len(self.tracks)
        lines.append(f"{'指标':<25} {'数量':>6} {'占比':>5}")
        lines.append(f"{'─'*40}")
        lines.append(f"{'稳定':<25} {stats['stable']:>6} {stats['stable']*100//max(t,1):>4}%")
        lines.append(f"{'分类跳变':<25} {stats['type_jump']['cnt']:>6} {stats['type_jump']['cnt']*100//max(t,1):>4}%  ID:{stats['type_jump']['ids']}")
        lines.append(f"{'检测丢失(track被杀)':<25} {stats['track_loss']['cnt']:>6} {stats['track_loss']['cnt']*100//max(t,1):>4}%  ID:{stats['track_loss']['ids']}")
        lines.append(f"{'框变形(box抖动)':<25} {stats['box_deform']['cnt']:>6} {stats['box_deform']['cnt']*100//max(t,1):>4}%  ID:{stats['box_deform']['ids']}")
        lines.append(f"{'tracking_time重置':<25} {stats['track_reset']['cnt']:>6} {stats['track_reset']['cnt']*100//max(t,1):>4}%  ID:{stats['track_reset']['ids']}")

        # ---- 框抖动 CV top10 ----
        if box_cv:
            lines.append(f"\n{'─'*60}")
            lines.append("框抖动量化 (变异系数CV top10):")
            lines.append(f"{'ID':<6} {'Length_CV':<12} {'Width_CV':<12} {'帧数':<8} {'类型':<12}")
            for oid, cv in sorted(box_cv.items(), key=lambda kv: kv[1]["lcv"]+kv[1]["wcv"], reverse=True)[:10]:
                hist = self.tracks[oid]
                t0 = hist[0]["type"] if hist else "?"
                lines.append(f"ID{oid:<4} {cv['lcv']:<12.4f} {cv['wcv']:<12.4f} {len(hist):<8} {t0:<12}")

        # ---- 主要问题判定 ----
        lines.append(f"\n{'─'*60}")
        scores = {
            "检测丢失": stats["track_loss"]["cnt"],
            "分类跳变": stats["type_jump"]["cnt"],
            "框回归不稳定": stats["box_deform"]["cnt"] + stats["pos_jump"]["cnt"],
        }
        primary = max(scores, key=scores.get)
        if scores[primary] == 0:
            lines.append("结论: ✅ 基本稳定")
        else:
            lines.append(f"结论: 🔴 主要问题是「{primary}」(影响{scores[primary]}/{t}个障碍物)")

        # ---- 每个 ID 完整序列 ----
        lines.append(f"\n{'='*90}")
        lines.append("完整跟踪序列")
        lines.append("=" * 90)
        for oid in sorted(self.tracks.keys()):
            hist = self.tracks[oid]
            types_seq = []
            for r in hist:
                if not types_seq or types_seq[-1] != r["type"]:
                    types_seq.append(r["type"])
            lines.append(f"\nID {oid}: {len(hist)}帧  {hist[0]['dist']:.0f}-{hist[-1]['dist']:.0f}m  类别:{'→'.join(types_seq)}")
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
        self.log(f"感知诊断日志 v2 - {TIMESTAMP}")
        self.log(f"话题: /apollo/perception/obstacles")
        self.log(f"注意: 本版本已移除所有过滤逻辑, 记录全部障碍物")
        self.log("")

        cyber.init("perception_diagnose_v2")
        node = cyber.Node("perception_diagnose_v2")
        node.create_reader("/apollo/perception/obstacles", PerceptionObstacles, self.on_obstacles)

        print(f"🚀 诊断v2启动, 日志: {LOG_FILE}")
        print(f"   已移除 EGO 过滤, 记录所有障碍物")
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
