# Apollo 逐源帧 Runtime TDFG 展示器

`build_runtime_tdfg_dashboard.py` 读取应用打点和已解析的 Record 消息索引，生成全量源帧账本、节点时间、消息依赖、Control 轨迹读取/复用、deadline 审计，以及可直接点击散点查看单帧 TDFG 的 HTML。

## 运行

### 从一次仿真原始目录一键生成

完整脚本交付目录为 `D:\data\tools\tdfg`，实现同时维护在本可复用目录；原 `D:\data\tdfg` 保留同步副本。对包含 `trace/`、`record/`、`log/` 的run，在 `D:\data` 下运行：

```powershell
python3 tools/tdfg/generate_tdfg.py --data "D:\data\202609081856"
```

指定输出目录时，命令形式为：

```bash
python3 tools/tdfg/generate_tdfg.py \
  --data "<数据目录>" \
  --out "<输出目录>"
```

`--out`可省略，默认输出目录为`<数据目录>/tdfg`，其中只放一个`tdfg.html`。PowerShell中可将上述命令写成一行，或使用反引号续行。

脚本默认沿用source header作为传感器生成时间和甘特图原点，无需再传`--source-is-generation-time`。双机同步沿用用户每次仿真前已完成同步的固定说明，当前run的时钟验证仍执行。旧参数`--run-dir`、`--output-dir`和`--source-is-generation-time`继续兼容；省略`--data`时使用当前目录。

默认输出：

- `<run-dir>/tdfg/tdfg.html`：最终输出目录中唯一的文件，可直接离线打开。
- `<run-dir>/.tdfg_work/analysis/`：整理后的输入、消息头、原始文件SHA、时钟与坐标核对。
- `<run-dir>/.tdfg_work/build/`：统计表、审计、构建数据和`pipeline_status.json`。自定义`--out`时使用带路径摘要的独立build子目录。

已有旧版多文件`tdfg/`且能确认属于本run时，构建成功后会将整个旧目录保存在`.tdfg_work/backups/`，再发布单个`tdfg.html`。跨文件系统的自定义输出使用输出目录旁的`.tdfg_backups/`。未知文件目录不会被自动清空；构建或发布失败时保留原报告。

`generate_tdfg.py`先调用`prepare_runtime_tdfg_run.py`，再以同一个Python解释器执行`build_runtime_tdfg_dashboard.py`；沿用原有HTML模板、统计口径和交互。原始`trace/record/log`只读。重复运行会完整重建脚本拥有的分析缓存，避免保留已删除输入；整理失败时保留上一次完整缓存。直接调用底层`build_runtime_tdfg_dashboard.py`时，时间原点仍由它的`--source-is-generation-time`选项指定。

其他可选参数：`--analysis-dir`、`--prepare-only`、`--data-only`、`--deadline-config`、`--node`、`--data-plugin-root`。只整理时：

```powershell
python3 tools/tdfg/generate_tdfg.py --data "D:\data\202609081856" --prepare-only
```

整理器接受当前`e2e_trace_v3`应用打点；从CSV中的`run_id`识别run并拒绝混run，应用`mono_ns`按该schema的`CLOCK_MONOTONIC_RAW`合同处理。Record使用已有解析CSV，`*_raw.jsonl`兼容实际为多行`raw_json`的CSV及真正JSON Lines。只复制展示器使用的表，保留零障碍物消息和缺失项；不需要先运行旧run的专用统计流程。未解析的二进制`.record`需要先在Apollo环境完成解析。

trace CSV末尾因采集中止而缺列的残行会记入`trace_input_issues.csv`及`audit.json`，不进入事件配对；原始文件保持不变，已观测的入口仍可保持“缺少出口”，不会补造阶段完成时间。文件中间的缺列记录和额外列继续明确报错。

时钟优先使用run根目录的`clock_snapshots.csv`。缺少快照时，按本run `trace_anchor`中的`(sensor_time_sec + ingress_ms/1000, preproc_enter_ns)`形成REALTIME与RAW的候选观测，使用整数纳秒分段插值，并以独立P1日志交叉核对。验证结果和全部样本写入`clock_preparation_validation.json`；此来源标记为trace anchor推导，不伪装成独立时钟快照，也不包含跨主机误差测量。门槛未通过时不启用source映射。

P1日志核对优先使用同PID、TID、源消息的`Enter`与后续`FRAME:Preprocess:Start`形成墙钟区间，检查输入打点映射后是否落在该区间内；日志与打点之间的实际执行间隔单独保留，不当作同瞬间的时钟误差。缺少后续Start日志时沿用近时刻差值检查。anchor留出验证仍要求至少10点、最大残差不超过100μs。

场景几何使用本run消息合同和同消息轨迹检查，写入`record_coordinate_validation.json`。可选车道层需要本run的`record/05_routing_map/lane_map_geometry.json`；原始run没有此文件时车道几何保持不可用。不能从历史run自动复制地图证据。

运行环境：Python 3.8+。正常生成HTML只使用Python标准库，无需Node、Codex或Data插件。`D:\data\tools\tdfg`包含脚本、策略、前端源码及已编译的离线模板，须整体复制；模板不含历史run数据，运行时填入当前run的完整数据。`--data-only`可选，仅用于跳过HTML导出。

在Orin上可直接使用：

```bash
python3 /media/ssd/apollo10/tools/tdfg/generate_tdfg.py \
  --data /media/ssd/apollo10/data/scb_data/20261209150225_3673040
```

在本工作区直接调用统计器（Python 3.8+）：

```powershell
python D:\data\reusable_scripts\tdfg\build_runtime_tdfg_dashboard.py `
  --analysis-dir D:\data\runtime-analysis-perfetto `
  --output-dir D:\data\output\runtime_tdfg_dashboard
```

统计及默认HTML导出均使用Python标准库。`--node`或`--data-plugin-root`显式覆盖用于开发时重新编译前端，此模式才要求Node与Data插件。脚本不启动服务、不操作采集设备，也不修改输入文件。

如需只根据已经导出的 JSON 重建 HTML：

```powershell
python D:\data\reusable_scripts\tdfg\render_dashboard.py `
  --payload D:\data\output\runtime_tdfg_dashboard\dashboard_data.json `
  --output-dir D:\data\output\runtime_tdfg_dashboard
```

入口`generate_tdfg.py`发布的`tdfg/tdfg.html`包含全部数据、脚本及样式。底层builder仍在独立工作目录生成`dashboard.html`和`reviewed_snapshot.json`，`html_build.json`中记录`mode="bundled_html"`；最终只将HTML原子发布为`tdfg.html`。直接调用底层builder/render时保留原文件名。已有`app/dist/`不代表这次生成结果。模板和源码SHA会在每次导出前核对，模板缺失或与前端源码不一致时明确报错。

开发维护前端时，显式传入`--data-plugin-root`执行原生构建，完成后固化新模板：

```powershell
python D:\data\reusable_scripts\tdfg\freeze_dashboard_template.py `
  --html D:\data\output\runtime_tdfg_dashboard\dashboard.html `
  --app-dir D:\data\output\runtime_tdfg_dashboard\app
```

固化器核对原生导出的数据与reviewed app一致、前端源码一致，原样保留编译后的JS和CSS，只移除旧数据和旧线程关联。随后整体同步新的模板、清单和源码到交付目录；Orin只填充数据，不重新编译前端。

Prediction和Planning默认展开proc主流程：只展示同proc线程、直接属于模块实例的第一层打点阶段，隐藏嵌套子阶段和worker细节。当前数据中Prediction为`container → perception → writer`，Planning为`runonce → writer`；没有进入runonce的实例只显示已观测的writer。完整原始节点仍保存在导出数据和折叠的明细表中。

### Record业务联动

`inputs/record/`下存在当前run的详细解析表时，展示器附加障碍物、Prediction轨迹、Planning轨迹和Control业务数据，放在TDFG下方。业务信息按同run、channel、输出序号和LiDAR标签精确关联；Control再按对应应用执行实例绑定，时间轴仍使用实际`proc_ready`选中轨迹时刻。未匹配消息保留缺失，不能用邻近时间、零值或前一条业务记录补齐。

仿真中途截断、Record晚开始或提前结束时，业务图逐消息使用打点与Record的精确身份交集。各图层独立取可对应的数据；Planning匹配且轨迹完整就可绘制，Perception、Prediction或Control缺少记录时分别保留不可用。全量打点账本和上方端到端统计继续保留原有采集范围，业务图的匹配范围记录在`record_overlap_audit.csv`及`record_business_audit.json.record_overlap`中。

空间检查按Planning消息及Prediction的每条轨迹分别保存为`usable`、`empty`、`failed`或`unavailable`。少量预测轨迹保留实际检查数；有效零障碍物消息和没有预测轨迹的对象均可独立显示，其他可用图层继续绘制。有限坐标、轨迹点完整性、自身航向一致性以及同消息对象与预测首点的一致性仍按对应图层检查，异常几何只影响它所属的消息或轨迹。

场景图将消息中的Apollo map/world XY统一平移到选中规划轨迹的局部原点，并保持X/Y等比例，不再次执行CARLA坐标翻转。空间图展示观测对象、预测轨迹及规划路径，不将它们视为同一时刻的物理真值。Planning负相对时间点是历史拼接段；Planning、Prediction点的`t`为各自轨迹相对秒，不能与Control的source-relative毫秒轴混用。

Control参考/当前车速来自纵向debug，执行预算沿用完整callback的10 ms规则；输出命令不是执行器实际响应。当前run的`speed_target`以及目标点v/a为全零字段，不用于目标速度/加速度展示。零障碍物消息、无预测轨迹对象、空Planning轨迹与record缺失分别显示。原始源帧、节点、deadline和复用统计不被业务联动改写。

Control输出消息精确匹配与内嵌轨迹身份一致性分别记录。空轨迹等情况下，应用选中轨迹与Control debug引用轨迹可能不同：仍保留属于同一callback的真实命令和debug值，并显示两份轨迹编号；空间图不将该目标点叠加为新轨迹的跟踪点。

### 高精地图车道层

在具有Apollo map protobuf的环境运行参数化提取器：

```bash
python extract_lane_map.py --map /path/to/base_map.bin --run-id <run-id> --output lane_map_geometry.json
```

把JSON放到当前分析目录的`inputs/record/05_routing_map/lane_map_geometry.json`。提取器保留`central_curve`、左右边界的每个独立line segment和原始XY精度，并记录地图SHA-256、道路归属及bbox。离线Windows页面构建仅需要JSON，不依赖Apollo protobuf。地图run_id或坐标域不符会中止，未提取时显示不可用。

场景图根据当前视窗裁剪真实地图车道，并提供“地图车道”“车道ID”开关；车道几何不参与视窗自动缩放，避免将局部场景缩小为整张地图。背景包含相交车道，ID仅标注可见的Planning参考线涉及车道段。`lane_ids_json`对应当前参考线，`target_lane_ids_json`对应目标参考线；多个ID可能是连续道路或路口连接段，不能解释成变道次数。两类ID原样保存在Planning摘要中，切帧、切轨迹时随之更新。

Perception、Prediction、Planning均先显示总览条，再按执行实例显示主流程节点。三个模块的主流程可独立勾选收起；Perception主流程为P1–P7。总览条保留时长和自身deadline，但不作为依赖连线端点。模块间消息边投影到具体节点的泳道，保留原始发布和输入时刻；Writer采用精确匹配的入口发布代理，不能采用退出时间。proc内相邻主流程的虚线只表示同线程观测顺序。收起子节点时同时隐藏相关连线，不将线接回总览。原始节点和消息边账本不变。

### Source header时间轴

根据用户的固定说明，每次仿真前均完成服务器与Orin双机时间同步；命令行无需提供同步说明。启用`--source-is-generation-time`时，脚本自动将该说明记录到校准元数据，仍用当前run的 `clock_snapshots.csv` 验证Orin REALTIME→RAW：偶数快照拟合、奇数快照验证，至少10个验证点、最大残差不超过100μs；最终采用全部快照的分段线性offset插值，整数纳秒运算，禁止外推。输出 `source_clock_validation.json`（参数、快照SHA、留出残差、同步说明）及 `source_clock_alignment.csv`（逐帧原始与映射时间）。

同步成功来自用户说明；Orin本机验证误差不能作为跨机误差上界。校准元数据保留同步来源和误差边界。当前run映射验证失败或时刻位于快照覆盖外时，不补造source位置；原始header始终保留。

用户明确指定将source header作为物理传感器生成时间时，增加 `--source-is-generation-time`。例如：

```powershell
python D:\data\reusable_scripts\tdfg\build_runtime_tdfg_dashboard.py `
  --analysis-dir D:\data\runtime-analysis-perfetto `
  --output-dir D:\data\output\runtime_tdfg_dashboard `
  --source-is-generation-time
```

此模式把原始header保存为 `generation_time_ns`，转换后的RAW保存为 `generation_time_raw_ns`；`generation_time_basis="user_defined_source_header"`记录用户指定的端点口径。`timeline_origin_ns`采用转换后的source RAW时刻，source节点相对时间为0；所有节点和Control读取的相对时间从同一原点重算，原始绝对时间、阶段耗时、signed slack和miss判定均不变。`ingress_ns`及`ingress_to_control_ms`仍保留原有P1入口代理口径。

`physical_e2e_ms`在该模式下等于source到首次实际Control选中轨迹的整数纳秒差，并重新统计分位数。即使边界帧缺少P1入口，只要source映射和Control端点存在也可计算。source转换不可用时，`timeline_origin_ns`和相关相对坐标显式为NA，不回退成伪source零点。校准元数据仍保留双机同步来自用户固定说明、误差上界未知及物理生成语义未独立验证的记录；该选项是端点定义选择，不会伪造独立验证证据。未启用选项时保持P1入口为时间原点，物理端到端为NA。

## 输入合同

当前适配器接受 `runtime-analysis-perfetto` 的导出布局，分析目录可以更换，未绑定 run 编号：

- `run_manifest.json`：必须有 `run_id`，并以 `application_clock_domain="CLOCK_MONOTONIC_RAW"` 声明应用时间域；也可由同run的 `clock_alignment.json.source_clock` 提供该声明。缺失、冲突或其他时间域会中止。不能混入其他时间域的 `mono_ns`。
- `inputs/trace/message_context/*.csv`：P1–P6、Fusion、Prediction、Planning、Control 的输入及输出身份和时间。P1 输入建立源帧全集，不能仅用进入 Prediction 的子集。
- `inputs/trace/fusion_inputs/*.csv`：主 LiDAR `is_main_sensor=1`、`sensor_kind=lidar` 血缘。其他缓存传感器不自动视为本次算法实际消费。
- `inputs/trace/events/*.csv`：callback 与内部阶段原始事件；保留实际 TID、重复调用、重试、未配对及跨 callback 的异步任务。
- `inputs/trace/prediction_worker_events/*.csv`：可选 worker 细阶段。
- `frame_instances.csv`：可选既有 Prediction F 编号和激活身份；缺席时按当前完整 Prediction 入口排序编号。
- `inputs/record_message_index.csv`：可选 Record header 身份交叉核对。Record 收件时间和消息 header 不能替代 Control 的实际读取打点。
- `*/perception_events/*.csv`：可选、部分 Perception 原始事件；不据此声称覆盖全 run。

使用精确 channel、trace、sequence、source tag 和实例身份关联；无法唯一确定的情况进入审计。源帧采用 **S** 编号，保留对应 **Prediction F** 编号；两者不是同一序列。搜索 `F665` 定位之前的 Prediction F665，`S665` 定位源账本第665行。

## 统计口径

- **Sensor→Control物理端到端**：默认需要点云物理生成语义与服务器→Orin时钟转换的当前run证据，证据缺失时输出 `physical_e2e_ms=null`。用户通过 `--source-is-generation-time` 明确指定source header为生成端点后，按该用户口径计算并保留定义依据；不会将原始Header直接与RAW相减。
- **入口→Control首次获取（代理）**：P1 input context 到精确匹配的 Control `proc_ready / local_view ready`。它表示轨迹已被选中；是否进入求解另行按同实例的 `solve_enter/exit` 验证。
- **读取与复用**：每份 Planning 输出单独计算首次读取和后续读取；`additional_reuses` 为各输出 `max(读取次数-1,0)` 之和。新轨迹的首次读取不计为上一轨迹复用。计数限于观测范围，跨边界或有缺口时保留状态。
- **时长与发布**：callback退出、Writer入口代理及阶段墙钟分别保留。Perception 全量缺少 callback退出时，只画输入→Writer代理区间；它可能包含等待。消息箭头以 Writer入口为出发点。并行和嵌套阶段累计量不等于 CPU 时间或关键路径。
- **分位数**：对所选范围内、起止可判定的逐源帧首次读取耗时进行 `(N-1)*q` 线性插值。未消费/缺端点帧留在账本，不补零。P95/P99是统计标记，不是deadline。
- **纳秒精度**：原始纳秒保留十进制字符串；先做整数差再换算ms。页面只解码当前选中帧，JSON使用无损节点编码，逐字段还原验证写入 `packing_validation.json`。

## Deadline

默认策略与 `deadline_policies.json` 一致，可通过 `--deadline-config` 更换：

| 策略 | Release / 完成 | Deadline |
| --- | --- | --- |
| `prediction_next_real_fusion_v1` | 当前Fusion输出 / Prediction proc_exit | 完整Fusion流紧邻的下一真实输出，包含未进入Prediction的中间消息 |
| `perception_stage_next_ready_proxy_v1` | 当前阶段input-ready代理 / Writer入口 | 下一已观测input-ready代理；P1采用自己的入口，其余阶段采用上游Writer入口 |
| `perception_next_p1_proxy_v1` | P1入口 / 对应Fusion Writer入口 | 下一已观测P1入口；单独显示为pipeline代理条 |
| `planning_next_real_prediction_v1` | 对应Prediction输出 / Planning proc_exit | 完整Prediction输出流紧邻的下一真实输出，包含未进入Planning的消息 |
| `proc_stage_next_ready_proxy_v1` | Prediction/Planning主流程阶段input-ready代理 / 阶段退出 | 完整模块、PID、同阶段流的下一次ready代理；首阶段用完整上游输出流下一真实输入边界，其余阶段用同次proc前一主流程阶段的退出 |
| `control_callback_10ms_v1` | Control proc_enter / proc_exit | proc_enter + 10 ms；严格超过为miss，恰好10 ms为meet |

这些更新边界是分析策略，Perception明确为代理；不是Apollo安全契约。完成严格晚于deadline才为miss，相等记meet，末端缺少后继时为NA。各策略分别计算分母和miss rate，不能混成一个模块miss rate。

Prediction/Planning只为同proc线程、callback边界内的第一层主流程阶段启用上述下一ready代理；嵌套阶段和worker不套用，阶段缺端点或没有后继时保留NA。ready使用上一阶段退出代理，并不是严格Reader入队时刻；缺失上一阶段结束时不拿本阶段开始补齐。所有后继在源帧血缘筛选前，从完整观测流构建，PID不同不混用。总览与子节点各用自身策略，不继承或投影父deadline。

Control预算按完整callback墙钟计算，包含本次proc_enter到proc_ready前的执行；实际轨迹选中端点仍保留proc_ready，不能与执行起点混用。超过10 ms的Control行标红，并显示callback耗时；详情保留起止、deadline和带符号slack。`control_execution_deadlines.csv`覆盖完整Control输入流，包含没有关联源帧的边界实例；其分母与TDFG已关联子集分列。

显式预算仍可放入 `node_budgets`，并覆盖对应节点默认策略：每条必须包含 `module`、`stage`、有限非负 `budget_ms`、`policy_id` 和非空 `evidence`，可选 `release="start"`。当前仅支持从节点实际开始计时的执行预算。`module`、`stage`使用`node_instances.csv`中的精确值；不能把P95直接当需求预算。

## 输出与核对

以下为底层构建文件，默认保存在`<run>/.tdfg_work/build/`；最终`<run>/tdfg/`仅含`tdfg.html`。

| 文件 | 内容 |
| --- | --- |
| `dashboard.html` | 可离线打开的完整交互展示 |
| `dashboard_data.json` | 全源帧与全部细节点，无损编码 |
| `source_frame_ledger.csv` | 源输入、下游映射、首次读取时延和缺口 |
| `node_instances.csv` | 展开的节点实例、原始ns、TID、阶段、端点语义 |
| `message_edges.csv` | 依赖边、关联证据与验证状态 |
| `planning_output_reuse.csv` | 每份轨迹的首次读取和额外复用、覆盖边界 |
| `control_consumption.csv` | 每次轨迹选中与对应求解证据 |
| `deadline_audit.csv` | release、完成点、deadline、signed slack与策略 |
| `unmatched_control.csv` | 缺少精确生产者或源血缘的Control读取 |
| `audit.json` / `input_manifest.csv` | 全量计数、输入SHA-256、时钟合同、关联问题 |
| `application_coverage.csv` | 各模块原始应用事件和输入输出的观测边界 |
| `trace_input_issues.csv` | 隔离的trace尾部截断行、缺失字段及原始解析内容 |
| `packing_validation.json` | 全节点逐字段无损还原验证 |
| `record_business_audit.json` | record业务表SHA、精确匹配覆盖、轨迹引用一致性及缺失项 |
| `record_overlap_audit.csv` | 每个源帧各模块的Record精确匹配数及可绘制空间范围 |

```powershell
python -m unittest discover -s D:\data\reusable_scripts\tdfg -p 'test_*.py' -v
```

测试包含合成边界与本地真实run抽样回归：多Planning分支、读取未求解、未消费保留、完整Fusion后继、deadline相等及末端NA、重复/乱序/缺端点、异步尾部、QP重试、纳秒精度和无损编码。真实run缓存不存在时，仅相应集成检查跳过。
