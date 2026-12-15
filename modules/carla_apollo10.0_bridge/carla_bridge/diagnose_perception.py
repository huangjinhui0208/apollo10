#!/usr/bin/env python3
"""
感知诊断工具 —— 全量记录 + 多维度分析

自动寻找 cyber_py3 路径, 不需要手动 source 环境。

用法（在 Apollo 容器内）:
  python3 modules/carla_apollo10.0_bridge/carla_bridge/tools/diagnose_perception.py

日志输出在同目录:  diagnose_perception_YYYYMMDD_HHMMSS.log
运行中按 Ctrl+C 停止, 日志末尾自动追加诊断结论。
"""

import sys
import signal
import math
import os
import time
from datetime import datetime

# ============================================================
# 自动寻找 cyber_py3 路径
# ============================================================
def find_cyber_path():
    """搜索可能的位置, 找到 cyber_py3 所在的根目录"""
    candidates = [
        # AEM 环境目录
        "/apollo_workspace/opt/apollo/neo/python",
        "/opt/apollo/neo/python",
        os.path.expanduser("~/.aem/envs/*/envroot/opt/apollo/neo/python"),
        "/home/hwq/.aem/envs/hwq/envroot/opt/apollo/neo/python",
        # Bazel 构建目录
        "/apollo_workspace/bazel-bin/cyber/python/internal",
        # dev/install 目录
        "/apollo_workspace/dev/install/apollo/cyber/python",
    ]

    # 通配符展开
    expanded = []
    for c in candidates:
        if "*" in c:
            import glob
            expanded.extend(glob.glob(c))
        else:
            expanded.append(c)

    for path in expanded:
        # 检查这个路径下有没有 cyber_py3
        for root, dirs, files in os.walk(path):
            if "cyber_py3" in dirs:
                return path
            # 检查 cyber.py 是否在子路径
            if root.endswith("cyber_py3") and "cyber.py" in files:
                # 返回需要加到 sys.path 的根目录
                return os.path.dirname(os.path.dirname(root))
    return None

# 添加路径
cyber_root = find_cyber_path()
if cyber_root and cyber_root not in sys.path:
    sys.path.insert(0, cyber_root)
    print(f"[INFO] 自动添加 cyber 路径: {cyber_root}")

# 尝试导入
try:
    import cyber_py3.cyber as cyber
    from modules.common_msgs.perception_msgs.perception_obstacle_pb2 import PerceptionObstacles
except ImportError as e:
    print(f"[ERROR] 导入 cyber_py3 失败: {e}")
    print("")
    print("尝试手动运行:")
    cyber_root_manual = find_cyber_path()
    if cyber_root_manual:
        print(f"  PYTHONPATH={cyber_root_manual}:$PYTHONPATH python3 {__file__}")
    else:
        print("  未找到 cyber_py3 路径, 请确认 Apollo 环境是否正确安装")
    sys.exit(1)

# ============================================================
# 可调参数
# ============================================================
BOX_DEFORM_THRESHOLD = 0.2        # box 尺寸变化 >20% 记为变形事件
POS_JUMP_THRESHOLD = 3.0          # 位置跳变 >3m 记为异常
EGO_RADIUS = 3.0                  # 距离原点 <3m 视为自车, 过滤掉
MAX_OBSERVE_SECONDS = 600         # 最长运行时间(10分钟)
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
        self.tracks = {}
        self.ego_pose = None
        self.running = True
        self.log_fp = None
        self.start_time = time.time()
        signal.signal(signal.SIGINT, self._stop)

    def _stop(self, *args):
        self.running = False

    def log(self, msg, also_print=True):
        if self.log_fp:
            self.log_fp.write(msg + "\n")
            self.log_fp.flush()
        if also_print:
            print(msg)

    def _is_ego(self, x, y):
        if self.ego_pose is None:
            return False
        return math.hypot(x - self.ego_pose[0], y - self.ego_pose[1]) < EGO_RADIUS

    def on_obstacles(self, data):
        if not self.running:
            return
        self.frame += 1
        ts = data.header.timestamp_sec if data.header.HasField("timestamp_sec") else 0
        obs_count = len(data.perception_obstacle)
        ego_updated = False

        self.log(f"[FRAME {self.frame:>4}] ts={ts:.3f} count={obs_count}", also_print=False)

        for obj in data.perception_obstacle:
            oid = obj.id
            x, y, z = obj.position.x, obj.position.y, obj.position.z

            if (oid == 0 or (hasattr(obj, 'source') and obj.source == 0)) and not ego_updated:
                self.ego_pose = (x, y)
                ego_updated = True

            if self._is_ego(x, y):
                self.log(f"  [FILTERED] ID={oid:<4} pos=({x:.2f},{y:.2f}) ← 过滤(自车)", also_print=False)
                continue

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
                "type": otype,
                "sub_type": sub_type,
                "x": round(x, 2), "y": round(y, 2), "z": round(z, 2),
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
                f"pos=({x:>7.2f},{y:>7.2f},{z:>5.2f}) "
                f"box=({length:>5.2f},{width:>5.2f},{height:>5.2f}) "
                f"theta={theta:>6.2f} vel={vel_mag:>5.2f} "
                f"conf={confidence if confidence>=0 else -1:>5.2f} "
                f"track_t={tracking_time:.2f}"
            )
            if event_str:
                log_line += f" | {event_str}"
            self.log(log_line, also_print=(event_str not in ("[NEW]", "")))

    def _compare(self, prev, cur):
        events = []
        gap = cur["frame"] - prev["frame"] - 1
        if gap > 0:
            events.append(f"GAP={gap}")

        if prev["type"] != cur["type"]:
            events.append(f"TYPE:{prev['type']}→{cur['type']}")

        dx = cur["x"] - prev["x"]
        dy = cur["y"] - prev["y"]
        dist = math.hypot(dx, dy)
        if dist > POS_JUMP_THRESHOLD:
            events.append(f"POS_JUMP:{dist:.2f}m")

        lr = abs(cur["length"] - prev["length"]) / max(prev["length"], 0.01) if prev["length"] > 0 else 0
        wr = abs(cur["width"] - prev["width"]) / max(prev["width"], 0.01) if prev["width"] > 0 else 0
        hr = abs(cur["height"] - prev["height"]) / max(prev["height"], 0.01) if prev["height"] > 0 else 0
        if lr > BOX_DEFORM_THRESHOLD or wr > BOX_DEFORM_THRESHOLD or hr > BOX_DEFORM_THRESHOLD:
            events.append(f"BOX_DEFORM L{prev['length']:.1f}→{cur['length']:.1f} W{prev['width']:.1f}→{cur['width']:.1f} H{prev['height']:.1f}→{cur['height']:.1f}")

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
        else:
            elapsed = time.time() - self.start_time
            lines.append(f"运行时间:       {elapsed:.0f}s  | 总帧数: {self.frame}  | 帧率: {self.frame/max(elapsed,1):.2f}Hz")
            lines.append(f"障碍物ID总数:   {len(self.tracks)}")
            lines.append(f"阈值: BOX_DEFORM>{BOX_DEFORM_THRESHOLD*100:.0f}%  POS_JUMP>{POS_JUMP_THRESHOLD:.0f}m  EGO_RADIUS<{EGO_RADIUS:.0f}m")
            lines.append("")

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

                if len(lengths) > 2:
                    ml = sum(lengths)/len(lengths)
                    sl = math.sqrt(sum((v-ml)**2 for v in lengths)/len(lengths))
                    cv_l = sl/max(ml,0.01)
                else:
                    cv_l = 0
                if len(widths) > 2:
                    mw = sum(widths)/len(widths)
                    sw = math.sqrt(sum((v-mw)**2 for v in widths)/len(widths))
                    cv_w = sw/max(mw,0.01)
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

                if "type_jump" in flags: stats["type_jump"]["cnt"]+=1; stats["type_jump"]["ids"].append(oid)
                if "track_loss" in flags: stats["track_loss"]["cnt"]+=1; stats["track_loss"]["ids"].append(oid)
                if "box_deform" in flags: stats["box_deform"]["cnt"]+=1; stats["box_deform"]["ids"].append(oid)
                if "pos_jump" in flags: stats["pos_jump"]["cnt"]+=1; stats["pos_jump"]["ids"].append(oid)
                if "track_reset" in flags: stats["track_reset"]["cnt"]+=1; stats["track_reset"]["ids"].append(oid)
                if not flags: stats["stable"]+=1

            t = len(self.tracks)
            lines.append(f"{'指标':<25} {'数量':>6} {'占比':>6}  涉及ID")
            lines.append(f"{'─'*65}")
            lines.append(f"{'稳定跟踪':<25} {stats['stable']:>6} {stats['stable']*100//max(t,1):>5}%")
            lines.append(f"{'分类跳变(type)':<25} {stats['type_jump']['cnt']:>6} {stats['type_jump']['cnt']*100//max(t,1):>5}%  {stats['type_jump']['ids']}")
            lines.append(f"{'检测丢失(track被杀)':<25} {stats['track_loss']['cnt']:>6} {stats['track_loss']['cnt']*100//max(t,1):>5}%  {stats['track_loss']['ids']}")
            lines.append(f"{'框变形(box抖动)':<25} {stats['box_deform']['cnt']:>6} {stats['box_deform']['cnt']*100//max(t,1):>5}%  {stats['box_deform']['ids']}")
            lines.append(f"{'位置跳变':<25} {stats['pos_jump']['cnt']:>6} {stats['pos_jump']['cnt']*100//max(t,1):>5}%  {stats['pos_jump']['ids']}")
            lines.append(f"{'tracking_time重置':<25} {stats['track_reset']['cnt']:>6} {stats['track_reset']['cnt']*100//max(t,1):>5}%  {stats['track_reset']['ids']}")

            lines.append(f"\n{'─'*60}")
            lines.append("框抖动量化 (变异系数CV前10, 越大表示帧间抖动越剧烈):")
            lines.append(f"{'ID':<6} {'Length_CV':<12} {'Width_CV':<12} {'出现帧数':<10}")
            for oid, cv in sorted(box_cv.items(), key=lambda kv: kv[1]["lcv"]+kv[1]["wcv"], reverse=True)[:10]:
                lines.append(f"ID{oid:<4} {cv['lcv']:<12.4f} {cv['wcv']:<12.4f} {len(self.tracks[oid]):<10}")

            lines.append(f"\n{'─'*60}")
            scores = {
                "检测丢失(track被杀)": stats["track_loss"]["cnt"],
                "分类跳变(VEHICLE/BICYCLE)": stats["type_jump"]["cnt"],
                "框回归不稳定(box+pos抖动)": stats["box_deform"]["cnt"]+stats["pos_jump"]["cnt"],
            }
            primary = max(scores, key=scores.get)
            if scores[primary] == 0:
                lines.append("结论: ✅ 感知基本稳定")
            else:
                lines.append(f"结论: 🔴 主要问题是「{primary}」(影响{scores[primary]}/{t}个障碍物)")
                if "检测丢失" in primary:
                    lines.append("  推测: 点云稀疏 → 检测漏帧 → track 被杀重建")
                    lines.append("  建议: ①增加points_per_second ②加大reserved_invisible_time ③降低min_points_threshold")
                elif "分类跳变" in primary:
                    lines.append("  推测: CenterPoint 分类头在决策边界波动")
                    lines.append("  建议: ①检查type_classifiers.property混淆矩阵 ②加大temporal_window")
                else:
                    lines.append("  推测: 点云帧间特征不稳定 → box 回归抖动")
                    lines.append("  建议: ①增加points_per_second ②打开enable_fuse_frames")

            lines.append(f"\n{'='*90}")
            lines.append("完整跟踪序列 (按ID)")
            lines.append("=" * 90)
            for oid in sorted(self.tracks.keys()):
                hist = self.tracks[oid]
                types_seq = []
                for r in hist:
                    if not types_seq or types_seq[-1] != r["type"]:
                        types_seq.append(r["type"])
                lines.append(f"\nID {oid}: {len(hist)}帧 类别变化: {'→'.join(types_seq)}")
                for r in hist:
                    lines.append(
                        f"  帧{r['frame']:>4} | {r['type']:<10} ({r['x']:>7.2f},{r['y']:>7.2f},{r['z']:>5.2f})"
                        f" box({r['length']:.2f},{r['width']:.2f},{r['height']:.2f})"
                        f" θ={r['theta']:.2f} v={r['vel']:.2f} c={r['conf']:.2f} tt={r['tracking_time']:.2f}"
                    )

        for line in lines:
            self.log(line)

    def run(self):
        self.log_fp = open(LOG_FILE, "w", encoding="utf-8")
        self.log(f"感知诊断日志 - {TIMESTAMP}")
        self.log(f"话题: /apollo/perception/obstacles")
        self.log(f"阈值: BOX_DEFORM>{BOX_DEFORM_THRESHOLD*100:.0f}%  POS_JUMP>{POS_JUMP_THRESHOLD:.0f}m  EGO_RADIUS<{EGO_RADIUS:.0f}m")
        self.log("")

        cyber.init("perception_diagnose")
        node = cyber.Node("perception_diagnose")
        node.create_reader("/apollo/perception/obstacles", PerceptionObstacles, self.on_obstacles)

        print(f"🚀 诊断启动, 日志: {LOG_FILE}")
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
