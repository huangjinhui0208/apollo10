#!/usr/bin/env python3
"""
快速测试对齐工具
"""
from carla_apollo_aligner import CarlaApolloAligner
from pathlib import Path

# 直接指定文件，避免加载太多
carla_log = "data/carla_log/carla_collision_events_20260626182044.jsonl"

apollo_files = [
    ("data/log/planning.log.INFO.20260626-181829.2093340", "planning"),
    ("data/log/control.log.INFO.20260626-181833.2093702", "control"),
    ("data/log/guardian.log.INFO.20260626-181832.2093665", "guardian"),
    ("data/log/perception.log.INFO.20260626-181840.2093611", "perception"),
    ("data/log/prediction.log.INFO.20260626-181832.2093525", "prediction"),
]

# 创建对齐器
aligner = CarlaApolloAligner(carla_log)
aligner.load_carla_collisions()

# 直接加载指定文件
for path, module in apollo_files:
    aligner.load_apollo_log(path, module)

# 分析第一个碰撞（默认前后各5秒）
aligner.analyze_collision(collision_index=0, seconds_before=5, seconds_after=5)
