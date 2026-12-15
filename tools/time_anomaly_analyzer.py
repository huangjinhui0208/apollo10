#!/usr/bin/env python3
"""
时间异常分析器 - 区分功能异常和时间异常
"""

import re
import sys
import argparse
from collections import defaultdict, Counter
from datetime import datetime


class AnomalyClassifier:
    """异常分类器 - 区分时间异常和功能异常"""
    
    # 时间异常的关键词和模式
    TIME_ANOMALY_PATTERNS = [
        # 数据新鲜度相关
        (r'data\s*age', 'data_age', '数据新鲜度异常'),
        (r'latency', 'latency', '延迟异常'),
        (r'FRAME_STATISTICS', 'frame_statistics', '帧统计延迟'),
        
        # 时间戳相关
        (r'timestamp.*too\s*old', 'timestamp_old', '时间戳过旧'),
        (r'timestamp.*too\s*new', 'timestamp_new', '时间戳过新'),
        (r'time.*mismatch', 'time_mismatch', '时间不匹配'),
        (r'current\s*time.*smaller', 'time_smaller', '当前时间过小'),
        
        # 同步相关
        (r'sync.*fail', 'sync_fail', '同步失败'),
        (r'Cannot\s*find\s*Matching\s*IMU', 'imu_mismatch', 'IMU时间匹配失败'),
        
        # 周期/频率相关
        (r'period.*unstable', 'period_unstable', '周期不稳定'),
        (r'frequency.*low', 'frequency_low', '频率过低'),
        
        # 消息延迟/丢失
        (r'message.*delay', 'msg_delay', '消息延迟'),
        (r'message.*lost', 'msg_lost', '消息丢失'),
        (r'skip.*message', 'msg_skip', '消息跳过'),
        
        # 等待相关
        (r'wait.*too\s*long', 'wait_long', '等待时间过长'),
        (r'timeout', 'timeout', '超时'),
    ]
    
    # 功能异常的关键词和模式
    FUNCTIONAL_ANOMALY_PATTERNS = [
        # 规划失败
        (r'planner\s*failed', 'planner_fail', '规划器失败'),
        (r'PLANNING_ERROR', 'planning_error', '规划错误'),
        (r'Fail\s*to\s*aggregate', 'aggregate_fail', '轨迹聚合失败'),
        (r'path\s*data\s*is\s*empty', 'path_empty', '路径为空'),
        (r'Path\s*is\s*empty', 'path_empty', '路径为空'),
        
        # 优化失败
        (r'optimizer\s*failed', 'optimizer_fail', '优化器失败'),
        (r'primal\s*infeasible', 'primal_infeasible', '原问题不可行'),
        (r'fallback.*failed', 'fallback_fail', '回退失败'),
        
        # 边界/约束问题
        (r'Too\s*far\s*out\s*of\s*lane', 'out_of_lane', '偏离车道'),
        (r'Decide\s*path\s*bound\s*failed', 'path_bound_fail', '路径边界失败'),
        
        # 控制异常
        (r'planning\s*has\s*no\s*trajectory\s*point', 'no_trajectory', '无轨迹点'),
        (r'Estop\s*triggered', 'estop', '紧急停车触发'),
        (r'Failed\s*to\s*produce\s*control\s*command', 'control_fail', '控制命令生成失败'),
        
        # 感知异常
        (r'Fusion\s*receive\s*message\s*with\s*error', 'fusion_error', '融合错误'),
        
        # 预测异常
        (r'Ego\s*obstacle\s*nullptr', 'ego_null', '自车障碍为空'),
        (r'Ego\s*vehicle\s*not\s*found', 'ego_not_found', '未找到自车'),
        (r'Localization\s*message\s*has\s*no\s*position', 'localization_invalid', '定位无效'),
    ]
    
    def __init__(self):
        self.time_anomalies = []
        self.functional_anomalies = []
        self.all_logs = []
        
    def classify_line(self, line, line_num):
        """分类单条日志行"""
        result = {
            'line_num': line_num,
            'line': line.strip(),
            'type': 'normal',
            'category': None,
            'description': None,
            'timestamp': self._extract_timestamp(line)
        }
        
        # 先检查时间异常
        for pattern, category, desc in self.TIME_ANOMALY_PATTERNS:
            if re.search(pattern, line, re.IGNORECASE):
                result['type'] = 'time_anomaly'
                result['category'] = category
                result['description'] = desc
                self.time_anomalies.append(result)
                return result
        
        # 再检查功能异常
        for pattern, category, desc in self.FUNCTIONAL_ANOMALY_PATTERNS:
            if re.search(pattern, line, re.IGNORECASE):
                result['type'] = 'functional_anomaly'
                result['category'] = category
                result['description'] = desc
                self.functional_anomalies.append(result)
                return result
        
        # 普通日志
        self.all_logs.append(result)
        return result
    
    def _extract_timestamp(self, line):
        """从日志行提取时间戳"""
        # Apollo日志格式: E0607 17:55:50.678362
        match = re.search(r'([EWI])\s*(\d{4})\s+(\d{2}:\d{2}:\d{2}\.\d+)', line)
        if match:
            return match.group(3)
        return None
    
    def analyze_file(self, file_path):
        """分析单个日志文件"""
        print(f"正在分析文件: {file_path}")
        
        try:
            with open(file_path, 'r', encoding='utf-8', errors='ignore') as f:
                for line_num, line in enumerate(f, 1):
                    self.classify_line(line, line_num)
                    
        except Exception as e:
            print(f"读取文件失败: {e}")
            return False
        
        return True
    
    def print_summary(self):
        """打印分析摘要"""
        print("\n" + "="*80)
        print("异常分析摘要")
        print("="*80)
        
        total_time = len(self.time_anomalies)
        total_functional = len(self.functional_anomalies)
        
        print(f"\n时间异常总数: {total_time}")
        print(f"功能异常总数: {total_functional}")
        
        if total_time > 0:
            print("\n时间异常分类:")
            time_cats = Counter(a['category'] for a in self.time_anomalies)
            for cat, count in time_cats.most_common():
                desc = next((d for p, c, d in self.TIME_ANOMALY_PATTERNS if c == cat), cat)
                print(f"  - {desc} ({cat}): {count}次")
        
        if total_functional > 0:
            print("\n功能异常分类:")
            func_cats = Counter(a['category'] for a in self.functional_anomalies)
            for cat, count in func_cats.most_common():
                desc = next((d for p, c, d in self.FUNCTIONAL_ANOMALY_PATTERNS if c == cat), cat)
                print(f"  - {desc} ({cat}): {count}次")
    
    def filter_time_anomalies_only(self, output_file=None):
        """只输出时间异常，排除功能异常"""
        print("\n" + "="*80)
        print("时间异常详情 (已排除功能异常)")
        print("="*80)
        
        if not self.time_anomalies:
            print("\n未发现时间异常")
            return
        
        # 按时间戳排序
        sorted_time = sorted(self.time_anomalies, 
                            key=lambda x: x['timestamp'] or '')
        
        output_lines = []
        
        for anomaly in sorted_time:
            line_info = f"[行 {anomaly['line_num']}] [{anomaly['category']}] {anomaly['description']}"
            log_line = anomaly['line'][:120] + '...' if len(anomaly['line']) > 120 else anomaly['line']
            
            output_line = f"{line_info}\n  {log_line}\n"
            output_lines.append(output_line)
            print(output_line)
        
        if output_file:
            with open(output_file, 'w', encoding='utf-8') as f:
                f.write("时间异常分析报告\n")
                f.write("="*80 + "\n\n")
                f.writelines(output_lines)
            print(f"\n时间异常已保存到: {output_file}")
    
    def filter_functional_anomalies_only(self, output_file=None):
        """只输出功能异常，排除时间异常"""
        print("\n" + "="*80)
        print("功能异常详情 (已排除时间异常)")
        print("="*80)
        
        if not self.functional_anomalies:
            print("\n未发现功能异常")
            return
        
        # 按时间戳排序
        sorted_func = sorted(self.functional_anomalies, 
                            key=lambda x: x['timestamp'] or '')
        
        output_lines = []
        
        for anomaly in sorted_func:
            line_info = f"[行 {anomaly['line_num']}] [{anomaly['category']}] {anomaly['description']}"
            log_line = anomaly['line'][:120] + '...' if len(anomaly['line']) > 120 else anomaly['line']
            
            output_line = f"{line_info}\n  {log_line}\n"
            output_lines.append(output_line)
            print(output_line)
        
        if output_file:
            with open(output_file, 'w', encoding='utf-8') as f:
                f.write("功能异常分析报告\n")
                f.write("="*80 + "\n\n")
                f.writelines(output_lines)
            print(f"\n功能异常已保存到: {output_file}")


def main():
    parser = argparse.ArgumentParser(
        description='时间异常分析器 - 区分功能异常和时间异常'
    )
    parser.add_argument('log_file', help='要分析的日志文件路径')
    parser.add_argument('--time-only', action='store_true', 
                       help='只显示时间异常')
    parser.add_argument('--functional-only', action='store_true',
                       help='只显示功能异常')
    parser.add_argument('--output-time', help='时间异常输出文件')
    parser.add_argument('--output-functional', help='功能异常输出文件')
    
    args = parser.parse_args()
    
    classifier = AnomalyClassifier()
    
    if classifier.analyze_file(args.log_file):
        classifier.print_summary()
        
        if args.time_only or not args.functional_only:
            classifier.filter_time_anomalies_only(args.output_time)
        
        if args.functional_only or not args.time_only:
            classifier.filter_functional_anomalies_only(args.output_functional)


if __name__ == '__main__':
    main()
