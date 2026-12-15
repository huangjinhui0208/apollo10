# Orin / Apollo 一键性能采集与离线分析

这套工具只关注 Orin 上的 Apollo，统一采集：

- 系统整体与逐核 CPU
- 系统、Apollo cgroup、Apollo 进程内存
- Apollo 进程 CPU、RSS、PSS、nvmap GPU 分配、I/O、线程和缺页
- Cyber bvar dump 中的进程资源与 `proc_latency`
- Orin `tegrastats` 中的 GPU、EMC、RAM、温度和各命名电源轨功耗
- Linux `perf stat` PMU 计数器，或显式启用的短时 `perf record`

## 依赖

采集端只依赖 Python 3 标准库。按需安装：

- `perf`
- `tegrastats`

离线分析依赖 `tools/perf/requirements.txt`：

```bash
python3 -m pip install -r tools/perf/requirements.txt
```

使用 `perf stat -a` 或 `perf record -a` 通常需要 root 权限，或者提前配置
`kernel.perf_event_paranoid`。脚本只检查并记录当前权限，不会自动修改系统配置。

## 基本使用

开始采集，默认 1 Hz、Linux `perf stat` 模式：

```bash
sudo bash tools/perf/orin_monitor.sh start urban_01 --frequency 1
```

在 Orin 宿主机上建议显式指定 Apollo Docker 容器。这样会同时采集 cgroup
v1/v2 容器总量，并把逐进程采样严格限制在该容器内：

```bash
sudo bash tools/perf/orin_monitor.sh start urban_01 \
  --frequency 1 \
  --perf-mode stat \
  --pss-interval 30 \
  --container apollo_neo_dev_apollo10_dev \
  --cyber-dump-dir /media/ssd/apollo10/dumps \
  --output-root /media/ssd/apollo10/data/orin_perf
```

查看状态：

```bash
sudo bash tools/perf/orin_monitor.sh status
```

停止：

```bash
sudo bash tools/perf/orin_monitor.sh stop
```

分析：

```bash
bash tools/perf/orin_monitor.sh analyze urban_01
```

生成结果：

```text
/apollo/data/orin_perf/urban_01/analysis/
├── summary.md
├── system_summary.csv
├── per_core_summary.csv
├── process_summary.csv
├── process_pid_summary.csv
├── duplicate_processes.csv
├── process_timeseries.csv
├── process_data_quality.csv
├── cyber_summary.csv
├── cyber_all_summary.csv
├── disk_summary.csv
├── data_quality.csv
├── perf_summary.csv
├── perf_stat_timeseries.csv
├── perf_derived_timeseries.csv
├── tegrastats_summary.csv
├── tegrastats_timeseries.csv
└── figures/
    ├── cpu_overview.png
    ├── memory_overview.png
    ├── io_overview.png
    ├── tegra_overview.png
    ├── process_top.png
    ├── process_timeseries.png
    └── perf_derived.png
```

## 采样频率

使用 Hz：

```bash
sudo bash tools/perf/orin_monitor.sh start urban_02 --frequency 2
```

或者直接指定毫秒：

```bash
sudo bash tools/perf/orin_monitor.sh start urban_02 --interval-ms 500
```

最小允许间隔为 100 ms。正式长时间测试建议使用 1 Hz；复现短时尖峰时可使用
2～5 Hz。PSS 和 nvmap 默认每 10 秒读取一次，可单独设置：

```bash
sudo bash tools/perf/orin_monitor.sh start urban_03 \
  --frequency 2 \
  --pss-interval 10
```

读取大量进程的 `smaps_rollup` 可能造成短时单核尖峰。长时间低扰动基准建议把
`--pss-interval` 提高到 30～60 秒；分析报告会分别给出 PSS 采样时刻和其他时刻
的采集器 CPU 开销。

## Orin 显存口径

Orin 的 iGPU 与 CPU 共享系统 RAM，并不存在桌面独立显卡那种固定、独占的 VRAM
容量。因此报告区分以下指标：

- `tegrastats` 的 `RAM`：整机共享 RAM 使用量。
- `GR3D_FREQ`：GPU 利用率和频率，不是显存占用。
- `nvmap_mem_used_mb`：优先读取 `/proc/meminfo` 的 `NvMapMemUsed`，不存在时
  回退到 `/sys/kernel/debug/nvmap/stats/total_memory`，表示系统范围的
  device allocation 总量；两个节点都不可用时保持为空。
- `gpu_memory_mb`：从 `/sys/kernel/debug/nvmap/iovmm/maps` 读取的单进程
  nvmap 分配量，属于 best-effort 诊断指标。

单进程 nvmap 默认跟随 `--pss-interval 10` 每 10 秒采一次，并写入
`process_metrics.csv`；分析后会输出 `process_timeseries.csv` 和
`process_timeseries.png`。如果 debugfs 未挂载、无读取权限或当前 JetPack
不提供该节点，列值为空，`warnings.txt` 和报告会明确提示，不会把空值当成 0。

## Linux perf 模式

### stat：默认模式

```bash
sudo bash tools/perf/orin_monitor.sh start stat_01 --perf-mode stat
```

默认事件：

```text
task-clock
cycles
instructions
cache-references
cache-misses
branches
branch-misses
context-switches
cpu-migrations
page-faults
```

分析器会计算 IPC、cache miss rate、branch miss rate，并在 counter running
比例低于 90% 时提示 multiplex 风险。Orin 内核不支持的事件会被标记，不影响其他
资源数据落盘。

可覆盖事件：

```bash
sudo bash tools/perf/orin_monitor.sh start stat_02 \
  --perf-events cycles,instructions,branches,branch-misses
```

### off：只采资源

```bash
sudo bash tools/perf/orin_monitor.sh start resource_only --perf-mode off
```

适合建立最低扰动基线。

### record：热点诊断

```bash
sudo bash tools/perf/orin_monitor.sh start hotspot_01 \
  --perf-mode record \
  --record-frequency 49 \
  --call-graph fp
```

`record` 是显式高开销模式，不应作为长时间基准测试。建议只采 10～30 秒，并优先
使用保留 frame pointer 的 Apollo 构建。`dwarf` 栈展开开销通常更高。

停止后生成普通 perf 报告：

```bash
bash tools/perf/orin_monitor.sh analyze hotspot_01
```

分析器会生成 `analysis/perf_report.txt`。如果 PATH 中同时存在
`stackcollapse-perf.pl` 和 `flamegraph.pl`，还会自动生成
`analysis/flamegraph.svg`。

## Cyber dump

Apollo mainboard 会在 `/apollo/dumps` 下更新：

```text
<process>.system.data
<process>.data
<process>.latency.data
```

采集器不会启动原始 `cyber_performance` Flask 服务，而是监听这些快照的修改时间，
将每次更新追加到 `cyber_process_metrics.csv`，避免重复运行 `tegrastats`、
`vmstat`、`iostat`、`sar` 和 `nethogs`。

离线分析时，`cyber_summary.csv` 只保留在同一分析窗口内确实出现在
`process_metrics.csv` 的 PID，历史 dump 或已退出 PID 的原始统计另存为
`cyber_all_summary.csv`，避免陈旧 bvar 文件污染当前结论。

如果 dump 目录不同：

```bash
sudo bash tools/perf/orin_monitor.sh start urban_04 \
  --cyber-dump-dir /custom/apollo/dumps
```

## Apollo 进程发现

默认 `--process-scope auto`：

- Apollo 容器内：读取当前 cgroup 的全部进程，并排除采集器、`perf` 和
  `tegrastats` 自身。
- 宿主机指定 `--container`：兼容 cgroup v1、v2 和 Jetson hybrid 布局，
  读取目标 Docker 容器的全部进程及容器 CPU/内存总量。
- 宿主机未指定容器：按 Apollo 进程名和命令行正则过滤。

可强制选择：

```bash
sudo bash tools/perf/orin_monitor.sh start run_cgroup \
  --process-scope cgroup

sudo bash tools/perf/orin_monitor.sh start run_regex \
  --process-scope regex \
  --process-regex 'mainboard|planning|control|prediction'
```

宿主机上推荐：

```bash
sudo bash tools/perf/orin_monitor.sh start run_container \
  --container apollo_neo_dev_apollo10_dev
```

分析器还会列出同名模块的并发 PID，避免把重复启动的多个 Apollo 实例错误地按
单进程均值展示。

## 指定分析窗口

跳过启动期，只分析第 60～300 秒：

```bash
bash tools/perf/orin_monitor.sh analyze urban_01 \
  --start-s 60 \
  --end-s 300
```

`data_quality.csv` 会针对该窗口输出首个/末个样本、窗口首尾缺口、预期与实际
样本数、覆盖率、最大采样间隔、gap 数量，以及 `complete`、`incomplete`、
`no_data` 或 `event_driven` 状态。`process_data_quality.csv` 会按
`process_name + PID` 单独检查每个 Apollo 进程的窗口覆盖情况。

修改 CPU/GPU/EMC 饱和阈值：

```bash
bash tools/perf/orin_monitor.sh analyze urban_01 \
  --saturation-pct 85
```

## 采集器开销

`collector_metrics.csv` 单独记录采集器自己的 CPU、RSS、PSS 和 I/O，报告中的
`collector_cpu`、`collector_rss` 会汇总 supervisor、Linux `perf` 和
`tegrastats`，可直接用于判断观察者开销。容器 cgroup CPU 本身包含这些工具，
因此报告还会输出减去工具 CPU 后的 `apollo_estimated_cpu`。

建议分别运行：

1. `--perf-mode off`
2. `--perf-mode stat`
3. 短时间 `--perf-mode record`

用同一场景对比 Apollo 输出周期、系统 CPU、iowait 和 collector CPU。不要把
`perf record` 结果直接作为无扰动基准。

## 图表图例

所有 PNG 都包含指标名称和单位。多进程时序图最多展示平均 CPU 最高的 6 个
进程，并在每个子图图例中同时标明 Apollo 进程名和 PID；GPU 分配使用圆点标出
实际 nvmap 采样时刻，避免误认为它与 1 Hz CPU/RSS 同频采样。

## 安全行为

- 同一输出根目录一次只允许一个活动采集。
- `stop` 只会向活动状态文件中记录、且命令行匹配当前 run 目录的 supervisor
  PID 发送信号。
- 不使用 `killall`、`pkill` 或按名称批量停止进程。
- 每个 run 目录必须为空，避免覆盖既有数据。
- 采集器 SIGTERM 时会先停止 `perf` 和 `tegrastats`，再刷新 CSV 和
  `metadata.json`。
