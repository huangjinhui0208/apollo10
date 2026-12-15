# Phase B：LidarDetection 延迟注入实验 — 数据分析手册

本文档描述 CARLA + Apollo 路口前车场景下 **Phase B** 实验的完整分析流程。目标读者是**未参与实验设计的人**（含其他分析脚本/模型）：按本文步骤处理日志，应得到与主分析一致的数值。

---

## 1. 背景与实验目的

### 1.1 场景

- **平台**：CARLA 仿真 + Apollo 自动驾驶栈（感知 → 融合 → 预测 → 规划）。
- **道路**：直道接近路口；自车沿 +X 方向行驶，`ego_y ≈ -133 m`。
- **关键位置**：路口附近 **前车（目标车）** 静止或极慢，世界坐标 **`pos_x ≈ 310 m`**。
- **自车**：从远处加速接近路口，需在路口前对前车制动。

### 1.2 实验分两阶段

| 阶段 | 名称 | 操作 | 目的 |
|------|------|------|------|
| **Phase A** | 基线 | 不注入延迟 | 得到正常感知链下的首次检测距离 \(d_0\) 与正常时延 \(\tau_{\text{baseline}}\) |
| **Phase B** | 注入 | LidarDetection 每帧额外 `sleep(delay_ms)` | 模拟感知积压，验证 Planning **更晚看见前车 → 首次检测距离缩短 → 制动更急** |

### 1.3 核心假说（距离-时延关系）

在 inject 生效到首次检测到前车之间，自车以近似匀速 \(v_1\) 前进；感知链额外变慢 \(\tau\) 秒，则 Planning 「少看见」的距离约为：

\[
\Delta d^{\text{pred}} = v_1 \cdot \tau
\]

与实测首次检测距离缩短量对比：

\[
\Delta d^{\text{obs}} = d_0 - d_1
\]

若 \(|\Delta d^{\text{obs}} - \Delta d^{\text{pred}}|\) 较小，说明「感知变慢 → 检测距离缩短」可用简单运动学解释。

---

## 2. 车辆与坐标约定

### 2.1 自车（Ego）

- 日志字段：`planning.log` 中 `[PLANNING_EGO_STATE]` 的 `ego_x`, `ego_y`, `ego_speed`。
- `ego_x`：自车后轴中心在世界坐标 X（米），沿行驶方向增大。
- `ego_speed`：标量速度（m/s），分析中用作 \(v_1\) 的来源。
- 采样频率：约 **10 Hz**（每 ~0.1 s 一行）。

### 2.2 目标车 / 前车（Lead）

- 日志来源：`perception.log`（或 fusion 输出）中 `[FUSION_OBS]`。
- **识别条件**：`pos_x` 落在 **\[305, 315\] m**（路口前车区域），**不依赖** `id`、`type`。
- `pos_x`：障碍物中心 X（米）。
- **首次检测距离**：

\[
d = \text{lead\_x} - \text{ego\_x}
\]

其中 `lead_x` 取该行 `pos_x`，`ego_x` 取 **同一时刻**（行首墙钟最接近）的 planning `ego_x`。

> **注意**：\(d\) 是「Planning 首次从 Fusion 收到前车消息时的纵向间距」，**不是**最终停车距离、不是碰撞距离。最终停车位置还受制动曲线、规划约束等影响，本分析**不计算停车距离**。

### 2.3 关于障碍物 `id` 跳变

跟踪 ID 在全程会多次变化（如 102 → 82 → 119 → 124）。**分析时完全忽略 id 跳变**：

- 找 **时间最早** 的一条 `[FUSION_OBS]`，且 `pos_x ∈ [305, 315]`，即为「首次检测到路口前车」。
- 不要用「尾段 `stop by <id>` 的 id」去反查首次检测行。
- `stop by <id>` 仅用于判断本跑是否**有效进入 Phase B**（见 §4）。

---

## 3. 常量与初始量（固定参照）

从基线跑 **`202607091713`**（无 inject，约 39 s）标定：

| 符号 | 含义 | 数值 | 来源 |
|------|------|------|------|
| \(d_0\) | 基线首次检测距离 | **38.41 m** | 1713 首条 `FUSION_OBS` @ x≈310：`lead_x=310.028`, `ego_x=271.618` |
| \(\tau_{\text{baseline}}\) | 基线感知链时延 | **0.114 s** | 同上：`header_time − obs_time = 0.1138 s` |
| \(\tau_{\text{detect}}\) | 单次检测的 Fusion 时延 | \(=\) `header_time − obs_time` | 每条 `[FUSION_OBS]` 可算 |
| \(\tau\) | **inject 带来的额外时延** | \(=\tau_{\text{detect}} - \tau_{\text{baseline}}\) | 分析主指标 |

**可接受阈值（Phase B 有效 + 假说成立）**：

| 条件 | 阈值 | 说明 |
|------|------|------|
| 有效跑 | 尾段存在 `stop by <id>` 且 id 为障碍物（通常 >50，非红绿灯） | 表示规划确实对前车制动 |
| 主效应 | \(\Delta d^{\text{obs}} > 10\) m | 相对基线明显缩短 |
| 拟合 | \(\|\Delta d^{\text{obs}} - v_1\tau\| \le 5\) m（可放宽 10 m） | 运动学一致性 |

基线复现跑 `202607092002`（无 inject）首次检测 \(d_1 \approx 33\) m，与 \(d_0\) 同量级，可作 sanity check。

---

## 4. 跑次有效性判定

### 4.1 有效 Phase B 跑

1. 已执行 inject（`perception.log` 存在 `[LIDAR_DET_INJECT_CTRL] enabled=1`）。
2. `planning.log` **尾段**出现 `main_stop_reason=stop by <数字>`，且该 id 对应障碍物（非全程仅 `stop by` 红绿灯小 id）。
3. 能提取到首条 `[FUSION_OBS]` @ x≈310。

### 4.2 无效跑示例

| 目录 | 原因 |
|------|------|
| `202607091956` | 尾段无障碍物 `stop by`，仅交通灯制动 |
| `202607091716` | 未进入 Phase B 场景 / 无前车制动 |

无效跑**不参与** \(\Delta d\)、\(v_1\)、\(\tau\) 统计。

---

## 5. 物理量定义（完整）

| 符号 | 名称 | 定义 | 日志 / 计算方法 |
|------|------|------|-----------------|
| \(T_{\text{start}}\) | 积压开始时刻 | perception **首条** `[LIDAR_DET_INJECT_CTRL] enabled=1` 的**行首墙钟** | `perception.log` |
| \(T_{\text{detect}}\) | 首次检测时刻 | 首条 `[FUSION_OBS]` 且 `pos_x∈[305,315]` 的行首墙钟 | `perception.log` |
| \(d_0\) | 基线首次检测距离 | 基线跑的上式 \(d\) | 固定 **38.41 m** |
| \(d_1\) | inject 跑首次检测距离 | inject 跑的上式 \(d\) | 每次重算 |
| \(\Delta d^{\text{obs}}\) | 观测距离缩短 | \(d_0 - d_1\) | |
| \(\tau_{\text{detect}}\) | Fusion 发布时延 | `header_time − obs_time`（首条检测行） | 单位：秒 |
| \(\tau\) | 额外感知时延 | \(\tau_{\text{detect}} - \tau_{\text{baseline}}\) | \(\tau_{\text{baseline}}=0.114\) s |
| \(v_1\) | 窗口均速 | \(T_{\text{start}}\) 到 \(T_{\text{detect}}\)（闭区间）内 `ego_speed` 的**算术平均** | `planning.log` |
| \(\Delta d^{\text{pred}}\) | 预测距离缩短 | \(v_1 \cdot \tau\) | |
| 残差 | 拟合误差 | \(\|\Delta d^{\text{obs}} - \Delta d^{\text{pred}}\|\) | |

### 5.1 关键字段含义（易混）

| 字段 | 含义 | 常见误区 |
|------|------|----------|
| `obs_time` | 点云 `measurement_time` 经 tracking 传递后的障碍物时间戳 | **不是**「首次发现时刻」 |
| `header_time` | Fusion **发布该条消息**时的 `Clock::NowInSeconds()` | 用于算 \(\tau_{\text{detect}}\) |
| `inject_sleep_ms` | 该帧 LidarDetection 实际注入 sleep 时长 | 诊断用；**不作为**主公式里的 \(\tau\) |
| `total_ms`（`[LIDAR_DET_QUEUE]`） | 单帧 `msg_time → 处理完成` 总耗时 | 诊断 queue，不作主 \(\tau\) |
| 行首墙钟 `HH:MM:SS.ffffff` | glog 打印时刻，用于对齐 planning / 算 \(v_1\) 窗口 | 与 `header_time` 不同坐标系 |

### 5.2 \(T_{\text{start}}\) 为何不用 cmd.log？

| 取法 | 典型偏差 | 说明 |
|------|----------|------|
| `data/debug/lidar_det_delay_cmd.log` 的 `START` | 早 0.05–0.4 s | 命令写入 ≠ 下一帧点云进入 LidarDetection |
| **`[LIDAR_DET_INJECT_CTRL] enabled=1`**（**采用**） | 0 | 第一帧真正开始 inject 的时刻 |
| 首条 `[LIDAR_DET_QUEUE] inject_sleep_ms>0` | 晚 0.25–0.45 s | 该行在 **sleep + 检测完成之后** 才打印 |

`cmd.log START` 仅作交叉校验；若与 `INJECT_CTRL` 相差 **> 0.5 s**，检查 ctl 文件是否被及时读取。

---

## 6. 计算公式（汇总）

```
τ_detect  = header_time − obs_time          # 首条 FUSION_OBS@310
τ         = τ_detect − 0.114
d₁        = lead_x − ego_x                  # 首条 FUSION_OBS@310，ego_x 取最近 planning 行
Δd_obs    = 38.41 − d₁
v₁        = mean(ego_speed) over [T_start, T_detect]   # 闭区间，算术平均
Δd_pred   = v₁ × τ
残差      = |Δd_obs − Δd_pred|
```

**不采用**：检测瞬间单点 `ego_speed` 作为 \(v_1\)（拟合明显变差）；不采用 `total_ms/1000` 作为 \(\tau\)。

---

## 7. 逐步计算流程

```mermaid
flowchart TD
    A[选定跑次目录 data/scb_data/YYYYMMDDHHMM] --> B{尾段 stop by 障碍物?}
    B -->|否| X[无效跑，停止]
    B -->|是| C[perception: 首条 INJECT_CTRL enabled=1 → T_start]
    C --> D[perception: 首条 FUSION_OBS pos_x∈305,315 → T_detect, lead_x, header_time, obs_time]
    D --> E[planning: 找墙钟最接近 T_detect 的 EGO_STATE → ego_x]
    E --> F["d₁ = lead_x − ego_x"]
    F --> G["τ = (header_time − obs_time) − 0.114"]
    G --> H[planning: T_start..T_detect 内所有 ego_speed 算术平均 → v₁]
    H --> I["Δd_obs = 38.41 − d₁; Δd_pred = v₁×τ; 残差"]
    I --> J{Δd_obs>10m 且 残差≤5m?}
    J -->|是| Y[假说支持]
    J -->|否| Z[记录，检查异常]
```

### Step 0：准备文件

每个跑次目录 `data/scb_data/<tag>/log/` 至少需要：

- `perception.log.INFO.*`
- `planning.log.INFO.*`

inject 跑另可参考 `data/debug/lidar_det_delay_cmd.log`（非必须）。

### Step 1：判定有效

在 `planning.log` 搜索 `main_stop_reason=stop by `，看**最后若干条**是否出现障碍物 id（经验上 id > 50，且与路口场景一致）。**不需要**与首次 `FUSION_OBS` 的 id 相同。

### Step 2：提取 \(T_{\text{start}}\)

在 `perception.log` 中找**第一条**匹配：

```text
[LIDAR_DET_INJECT_CTRL] enabled=1
```

取该行行首时间，例如：

```text
I0709 19:33:23.795351 ... [LIDAR_DET_INJECT_CTRL] enabled=1 delay_ms=200 ...
                              ^^^^^^^^^^^^^^^^
                              T_start = 19:33:23.795351
```

基线跑（无 inject）无此步骤。

### Step 3：提取首次检测

在 `perception.log` 中按**时间顺序**扫描 `[FUSION_OBS]`，取**第一条**满足：

```text
305 <= pos_x <= 315
```

记录：行首墙钟 → \(T_{\text{detect}}\)，`pos_x` → `lead_x`，`header_time`，`obs_time`。

示例（基线 1713）：

```text
I0709 17:13:37.017980 ... [FUSION_OBS] ... header_time=1783588417.017799 obs_time=1783588416.903981 id=102 ... pos_x=310.028...
```

### Step 4：提取 \( \text{ego\_x} \)（与 \(T_{\text{detect}}\) 对齐）

在 `planning.log` 中搜索所有 `[PLANNING_EGO_STATE]`，取行首墙钟与 \(T_{\text{detect}}\) **绝对差最小**的一行，读 `ego_x`。

> 墙钟仅比较 `HH:MM:SS.ffffff` 即可（同一天采集）；无需换算 `planning_start_time`。

### Step 5：计算 \(d_1\)、\(\tau\)

```text
d₁ = lead_x − ego_x
τ_detect = header_time − obs_time
τ = τ_detect − 0.114
```

### Step 6：计算 \(v_1\)

在 `planning.log` 中取所有 `[PLANNING_EGO_STATE]`，保留行首墙钟 \(t\) 满足：

```text
T_start <= t <= T_detect    # 闭区间
```

对区间内所有 `ego_speed` 做**算术平均**（不用时间加权；样本数约 10–30）。

### Step 7：汇总与判定

```text
Δd_obs  = 38.41 − d₁
Δd_pred = v₁ × τ
残差    = |Δd_obs − Δd_pred|
```

---

## 8. 日志正则参考（便于脚本化）

行首时间（glog）：

```regex
^[IW]\d+ (\d{2}:\d{2}:\d{2}\.\d+)
```

| 目标 | 正则（Python 风格） |
|------|---------------------|
| INJECT_CTRL | `\[LIDAR_DET_INJECT_CTRL\] enabled=1` |
| FUSION_OBS | `\[FUSION_OBS\].* header_time=([\d.]+) obs_time=([\d.]+) id=(\d+).* pos_x=([\d.]+)` |
| EGO_STATE | `\[PLANNING_EGO_STATE\].* ego_x=([\d.]+).* ego_speed=([\d.]+)` |
| 有效性 | `main_stop_reason=stop by (\d+)` |

墙钟转秒（同一天）：

```python
def wall_to_sec(hms: str) -> float:
    h, m, s = hms.split(":")
    return int(h) * 3600 + int(m) * 60 + float(s)
```

---

## 9. 常见坑与边界情况

1. **`pos_x` 过滤过严**  
   只用 `x≈310` 的窄带（如 309–311）可能漏掉首条；推荐 **\[305, 315\]**。

2. **用 `id` 关联首次与尾段 stop**  
   id 会跳变；**禁止**用尾段 `stop by 124` 去筛首次 `FUSION_OBS`。

3. **`obs_time` 当「发现时间」**  
   `obs_time` 是点云测量时刻，整条链路传递后仍用它；\(\tau_{\text{detect}}\) 衡量的是 **Fusion 发布滞后**，不是 LidarDetection 单模块耗时。

4. **用 `[LIDAR_DET_QUEUE]` 行首作 \(T_{\text{start}}\)**  
   该行在 inject **结束之后**才打印，会系统性缩短 \(v_1\) 窗口（planning 10 Hz 时影响通常 < 0.3 m/s，但定义上不如 `INJECT_CTRL` 干净）。

5. **用 cmd.log START 作 \(T_{\text{start}}\)**  
   会多算 0.05–0.4 s 的高匀速样本，\(v_1\) 略偏高，残差略变差。

6. **检测瞬间单点速度作 \(v_1\)**  
   该时刻往往已减速，严重低估 \(v_1\)，残差变大；**必须用窗口均速**。

7. **把 `total_ms` 或 `inject_sleep_ms` 当 \(\tau\)**  
   `inject_sleep_ms` 是配置注入量；实际 \(\tau_{\text{detect}}\) 还含 queue 积压、下游模块，以 Fusion 的 `header_time − obs_time` 为准。

8. **混淆首次检测距离与停车距离**  
   \(d_1 \approx 22\) m 表示**第一次看见前车时**的车距，不是最终停在前车后的距离。停车距离需另从轨迹/定位分析，**不在本模型内**。

9. **无效跑强行代入公式**  
   无路口前车制动（如仅红灯停车）时，\(d_1\) 无意义，应标记无效。

10. **日志截断**  
    采集结束过早会丢尾段 `stop by` 或丢 `FUSION_OBS`；`tools/start_collect.sh` stop 后应有 **2 s padding**。

11. **`type` / `sub_type` 过滤**  
    基线可能 `type=3`，inject 跑可能 `type=0`；**不要按 type 过滤**，以 `pos_x` 区域为准。

---

## 10. 参考验算表（按本文流程重算）

基线：**1713**，\(d_0 = 38.41\) m，\(\tau_{\text{baseline}} = 0.114\) s。

| 跑次 | inject | \(T_{\text{start}}\) | \(d_1\) (m) | \(\Delta d^{\text{obs}}\) (m) | \(\tau\) (s) | \(v_1\) (m/s) | \(v_1\tau\) (m) | 残差 (m) | 首次 id | 尾段 stop id |
|------|--------|----------------------|-------------|-------------------------------|--------------|---------------|-----------------|----------|---------|--------------|
| 1713 | 无 | — | 38.41 | 0 | 0.114* | — | — | — | 102 | 124 |
| 1933 | 200 ms | 19:33:23.795351 | 22.1 | 16.3 | 2.36 | 7.36 | 17.3 | **1.0** | 82 | 105 |
| 1929 | 200 ms | 19:29:42.209434 | 17.3 | 21.1 | 3.07 | 6.43 | 19.8 | **1.3** | 161 | 176 |
| 2006 | 300 ms | 20:06:57.321311 | 6.7 | 31.7 | 3.81 | 8.32 | 31.7 | **0.0** | 132 | 145 |
| 1959 | 300 ms | 20:00:14.916005 | 12.5 | 25.9 | 3.80 | 6.20 | 23.5 | **2.4** | 169 | 179 |
| 1924 | 200 ms | 19:25:00.020128 | 15.7 | 22.7 | 2.59 | 6.49 | 16.8 | 5.9 | 213 | 233 |

\*1713 的 \(\tau\) 即 \(\tau_{\text{baseline}}\)，用于标定，不参与 \(\Delta d\) 拟合。

1924 残差偏大但仍 \(\Delta d^{\text{obs}} > 10\) m，主效应成立；可标为「拟合一般」。

---

## 11. Inject 控制与相关日志

### 11.1 启动注入

```bash
bash tools/debug_lidar_det_delay.sh start <delay_ms> [duration_s]
# 例：200 ms 注入 5 s
bash tools/debug_lidar_det_delay.sh start 200 5
```

- 控制文件：`data/debug/lidar_det_delay_ms`
- 命令审计：`data/debug/lidar_det_delay_cmd.log`（`START` / `STOP` 行）

### 11.2 Perception 注入相关日志标签

| 标签 | 时机 |
|------|------|
| `[LIDAR_DET_INJECT_CTRL] enabled=1` | 首帧读到 ctl，**\(T_{\text{start}}\)** |
| `[LIDAR_DET_INJECT]` | 每帧 sleep 前后（含 `before_sleep_time`） |
| `[LIDAR_DET_QUEUE]` | 处理完成后，若 `inject_sleep_ms>0` 或 queue 过长 |

代码位置：`modules/perception/lidar_detection/lidar_detection_component.cc`  
Fusion 日志：`modules/perception/multi_sensor_fusion/multi_sensor_fusion_component.cc`

---

## 12. 数据采集目录约定

```text
data/scb_data/<YYYYMMDDHHMM>/
  log/
    perception.log.INFO.<date>-<time>.<pid>
    planning.log.INFO.<date>-<time>.<pid>
    prediction.log.INFO.*   # 本分析可选
```

分析时取各模块**时间范围覆盖 Phase B 段**的 `*.INFO.*` 文件即可（通常每个模块一个主文件）。

---

## 13. 最小复现检查清单

下载数据后，按顺序自检：

- [ ] 基线 1713：首条 `FUSION_OBS` @ x≈310 → \(d_0 \approx 38.4\) m，\(\tau_{\text{detect}} \approx 0.11\) s
- [ ] inject 跑：存在 `INJECT_CTRL enabled=1`
- [ ] inject 跑：尾段 `stop by` 障碍物 id
- [ ] \(T_{\text{start}}\) 取自 **INJECT_CTRL**，不是 cmd.log
- [ ] \(d_1\) 用 `lead_x - ego_x`，ego 与 detect 墙钟对齐
- [ ] \(v_1\) 用 \([T_{\text{start}}, T_{\text{detect}}]\) 算术平均
- [ ] \(\tau\) 用 `header_time - obs_time - 0.114`
- [ ] 未用 id 关联首条检测与尾段 stop
- [ ] 无效跑（无障碍物 stop）已排除

---

## 14. 附录：与代码的时间戳语义

- `obs_time` ← `PerceptionObstacle.timestamp` ← tracking `latest_tracked_time` ← 点云 `measurement_time`（`msg_serializer.cc` 等）。
- Fusion 发布时 `header_time = Clock::NowInSeconds()`，故 \(\tau_{\text{detect}} = header\_time - obs\_time\) 表示 **从点云测量时刻到 Fusion 输出时刻** 的全链路滞后。
- Inject 在 LidarDetection `Proc()` 入口对**每帧** `sleep(delay_ms)`，导致后续帧 queue 堆积，\(\tau_{\text{detect}}\) 显著增大（2.5–3.9 s 量级），远大于配置的 200/300 ms。

---

*文档版本：2026-07-10；\(T_{\text{start}}\) 采用 perception 首条 `[LIDAR_DET_INJECT_CTRL] enabled=1`。*
