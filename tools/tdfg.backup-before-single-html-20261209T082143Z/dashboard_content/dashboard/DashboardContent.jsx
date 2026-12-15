import React, { useMemo, useRef, useState } from "react";
import { ChartMark, ChartTooltip, DataComponent, Dropdown, Section, useDataApp } from "../../data-app-public.jsx";
import { decodeFrame } from "./decodeFrame.mjs";
import { RecordBusinessPanel } from "./RecordBusinessPanel.jsx";
import { procFlowNodes, isOverviewNode, isMainFlowNode, timelineRows, timelineEdges } from "./procFlow.mjs";
import "./dashboard.css";

const MODULES = { perception: "Perception", prediction: "Prediction", planning: "Planning", control: "Control", source: "输入" };
const COLORS = { perception: "#5b8b77", prediction: "#8b78b8", planning: "#498ac1", control: "#d39339", source: "#83929c" };
const numeric = value => value !== null && value !== undefined && Number.isFinite(Number(value));
const ms = (value, digits = 2) => numeric(value) ? `${Number(value).toFixed(digits)} ms` : "不可用";
const baseModule = node => node.kind === "source" || node.module === "sensor" ? "source" : String(node.module ?? "source").split(".")[0].toLowerCase();
const moduleName = node => MODULES[baseModule(node)] ?? node.module ?? "其他";
const frameName = frame => `S${frame.source_index}`;
const predictionNames = frame => (frame.prediction_frame_indices ?? []).map(index => `F${index}`).join(", ");
const isPerceptionOverview = node => node.module === "perception.pipeline" && node.kind === "metric";
const shortLabel = node => node.kind === "source" ? "LiDAR source time" : isPerceptionOverview(node) ? "Perception总览（P1→Fusion）" : isOverviewNode(node) ? `${moduleName(node)}总览` : String(node.label ?? node.id ?? "节点");

function percentile(sorted, p) {
  if (!sorted.length) return null;
  const position = (sorted.length - 1) * p;
  const index = Math.floor(position);
  return sorted[index] + (sorted[Math.ceil(position)] - sorted[index]) * (position - index);
}

function parseMetadata(queries) {
  const value = queries?.runtime_metadata?.rows?.[0]?.payload;
  if (typeof value === "string") { try { return JSON.parse(value); } catch { return {}; } }
  return value ?? {};
}

function ResponseScatter({ rows, stats, selectedId, onSelect }) {
  const [focusedIndex, setFocusedIndex] = useState(0);
  const chartRef = useRef(null);
  const left = 58, right = 864, top = 22, bottom = 306;
  const minX = Math.min(...rows.map(row => row.source_index));
  const maxX = Math.max(...rows.map(row => row.source_index));
  const maxY = Math.max(1, ...rows.map(row => row.response_ms)) * 1.07;
  const x = value => left + (Number(value) - minX) / (maxX - minX || 1) * (right - left);
  const y = value => bottom - Number(value) / maxY * (bottom - top);
  const references = ["P99", "P95", "P50"].filter(name => numeric(stats[name])).map(name => ({ name, value: stats[name], y: y(stats[name]) })).sort((a, b) => a.y - b.y);
  references.forEach((item, index) => { item.labelY = Math.max(item.y, index ? references[index - 1].labelY + 18 : top + 4); });
  const moveFocus = (event, index) => {
    const step = event.key === "ArrowRight" || event.key === "ArrowDown" ? 1 : event.key === "ArrowLeft" || event.key === "ArrowUp" ? -1 : 0;
    if (!step && event.key !== "Home" && event.key !== "End") return;
    event.preventDefault();
    const next = event.key === "Home" ? 0 : event.key === "End" ? rows.length - 1 : Math.max(0, Math.min(rows.length - 1, index + step));
    setFocusedIndex(next);
    chartRef.current?.querySelector(`[data-frame-index="${next}"]`)?.focus();
  };
  return <div className="tdfg-scatter-scroller"><div ref={chartRef} className="tdfg-scatter" data-chart-interaction-root role="group" aria-label="逐源帧响应时间散点，左右方向键浏览，回车查看对应 TDFG" data-reviewed-rows>
    <svg viewBox="0 0 1000 350" width="100%" height="350" preserveAspectRatio="none" aria-hidden="true">
      {Array.from({ length: 6 }, (_, i) => { const value = maxY * i / 5, position = y(value); return <g key={i}><line className="tdfg-scatter-grid" x1={left} x2={right} y1={position} y2={position} /><text className="tdfg-scatter-tick" x={left - 10} y={position + 3} textAnchor="end">{value.toFixed(0)}</text></g>; })}
      {Array.from({ length: 7 }, (_, i) => { const value = minX + (maxX - minX) * i / 6; return <text key={i} className="tdfg-scatter-tick" x={x(value)} y={bottom + 23} textAnchor="middle">S{value.toFixed(0)}</text>; })}
      <text className="tdfg-scatter-tick" x={left} y={12}>ms</text>
      {references.map(item => <g key={item.name}><line className={`tdfg-percentile-line ${item.name === "P95" ? "is-p95" : ""}`} x1={left} x2={right} y1={item.y} y2={item.y} /><path className="tdfg-percentile-connector" d={`M${right},${item.y} L${right + 12},${item.labelY} L${right + 18},${item.labelY}`} /><text className="tdfg-percentile-label" x={right + 24} y={item.labelY + 3}>{item.name} {Number(item.value).toFixed(2)}</text></g>)}
    </svg>
    {rows.map((row, index) => <ChartMark key={row.id} className={`tdfg-scatter-dot ${selectedId === row.id ? "is-selected" : ""} ${row.miss_count ? "has-miss" : ""}`} style={{ left: `${x(row.source_index) / 10}%`, top: `${y(row.response_ms) / 3.5}%` }} data-frame-index={index} tabIndex={index === Math.min(focusedIndex, rows.length - 1) ? 0 : -1}
      aria-label={`${row.frame}${row.prediction_frames ? `，Prediction ${row.prediction_frames}` : ""}，响应 ${ms(row.response_ms)}，查看 TDFG`}
      tooltip={<ChartTooltip active label={`${row.frame}${row.prediction_frames ? ` · ${row.prediction_frames}` : ""}`} details={[{ label: "响应时间", value: ms(row.response_ms) }, { label: "Control 选中轨迹", value: `${row.control_use_count} 次` }, { label: "模块/节点 Miss 标记（未去重）", value: row.miss_count ?? 0 }]} />}
      context={{ kind: "chart", chartType: "scatter", label: row.frame, value: row.response_ms, row }}
      onFocus={() => setFocusedIndex(index)} onKeyDown={event => moveFocus(event, index)} onClick={event => { event.preventDefault(); onSelect(row.id); }} />)}
  </div></div>;
}

function deadlineLabel(node) {
  if (node.deadline_miss === true) return "Miss";
  if (node.deadline_miss === false) return "Meet";
  return node.deadline_status === "not_configured" || !node.deadline_policy_id ? "未配置" : "不可判定";
}

function endpointLabel(node) {
  if (isPerceptionOverview(node)) return "P1入口→Fusion Writer入口（整链路总览）";
  if (node.status === "input_to_writer_proxy") return "输入→Writer 代理";
  if (node.kind === "control") return "轨迹选中 / callback";
  if (node.kind === "source") return "物理传感器生成时间（按用户指定的source header口径）";
  if (node.kind === "stage") return "阶段墙钟";
  return "观测区间";
}

function NodeInspector({ node, close }) {
  if (!node) return null;
  return <aside className="tdfg-node-inspector" aria-label="节点详情" data-reviewed-rows>
    <div className="tdfg-inspector-heading"><strong>{shortLabel(node)}</strong><button onClick={close} type="button" aria-label="关闭节点详情">×</button></div>
    <dl>
      <div><dt>模块 / TID</dt><dd>{node.module} / {node.tid ?? "未知"}</dd></div>
      <div><dt>区间口径</dt><dd>{endpointLabel(node)}</dd></div>
      {node.kind === "source" && <><div><dt>原始header ns</dt><dd>{node.source_timestamp_ns ?? "未采集"}</dd></div><div><dt>对齐状态</dt><dd>{node.clock_alignment_status ?? "未验证"}</dd></div><div><dt>同步证据</dt><dd>{node.clock_alignment_evidence ?? "未提供"}</dd></div><div><dt>跨机误差上界</dt><dd>未保存，无法复核</dd></div><div><dt>转换口径</dt><dd>{node.clock_alignment_reason ?? "尚无可用转换"}</dd></div></>}
      <div><dt>相对时间</dt><dd>{ms(node.start_ms)} → {ms(node.end_ms)}</dd></div>
      <div><dt>区间时长</dt><dd>{ms(node.duration_ms)}</dd></div>{node.kind === "control" && <div><dt>Callback执行时长（10 ms预算）</dt><dd>{ms(node.execution_ms)}</dd></div>}
      {isPerceptionOverview(node) && <><div><dt>代理deadline端点</dt><dd>下一次P1输入入口</dd></div><div><dt>代理更新预算</dt><dd>{numeric(node.deadline_ms) && numeric(node.start_ms) ? ms(node.deadline_ms - node.start_ms) : "不可用"}</dd></div><div><dt>超出代理边界</dt><dd>{numeric(node.signed_slack_ms) ? ms(Math.max(0, -node.signed_slack_ms)) : "不可用"}</dd></div></>}
      <div><dt>原始开始 ns</dt><dd>{node.start_ns ?? "不可用"}</dd></div>
      <div><dt>原始结束 ns</dt><dd>{node.end_ns ?? "不可用"}</dd></div>
      <div><dt>Callback 退出</dt><dd>{ms(node.callback_end_ms)}</dd></div>
      <div><dt>发布代理点</dt><dd>{ms(node.publish_ms)}</dd></div>
      <div><dt>Deadline</dt><dd>{numeric(node.deadline_ms) ? ms(node.deadline_ms) : "未配置 / 不可用"}</dd></div>
      <div><dt>Deadline 完成端点</dt><dd>{ms(node.deadline_completion_ms)}</dd></div>
      <div><dt>完成端点口径</dt><dd>{node.deadline_completion_semantics ?? "未配置 / 不可用"}</dd></div>
      <div><dt>带符号 Slack</dt><dd>{ms(node.signed_slack_ms)} · {deadlineLabel(node)}</dd></div>
      <div><dt>Deadline 策略</dt><dd>{node.deadline_policy_id ?? "未配置"}</dd></div>
      <div><dt>状态</dt><dd>{node.status ?? "—"}</dd></div>
    </dl>
    <details><summary>关联键与来源</summary><pre>{JSON.stringify({ id: node.id, original_id: node.original_id, parent_id: node.parent_id, source: node.source }, null, 2)}</pre></details>
  </aside>;
}

function Timeline({ frame, onSelectNode }) {
  const [expanded, setExpanded] = useState({ perception: true, prediction: true, planning: true });
  const [zoom, setZoom] = useState("1");
  const [selectedNodeId, setSelectedNodeId] = useState(null);
  const [showEdges, setShowEdges] = useState(true);
  const allNodes = frame.nodes ?? [];
  const selectNode = id => { setSelectedNodeId(id); onSelectNode?.(allNodes.find(node => node.id === id)); };
  const flowNodes = useMemo(() => procFlowNodes(allNodes), [allNodes]);
  const nodes = useMemo(() => timelineRows(flowNodes, expanded), [flowNodes, expanded]);
  const rowMap = useMemo(() => new Map(nodes.map((node, i) => [node.id, i])), [nodes]);
  const points = nodes.flatMap(node => [node.start_ms, node.end_ms, node.deadline_ms]).filter(numeric).map(Number);
  const minimum = Math.min(0, ...points);
  const maximum = Math.max(1, ...points);
  const span = maximum - minimum;
  const plotWidth = 1000 * Number(zoom);
  const rowHeight = 39;
  const plotHeight = Math.max(rowHeight, nodes.length * rowHeight);
  const x = value => 20 + (Number(value) - minimum) / span * (plotWidth - 45);
  const color = node => COLORS[baseModule(node)] ?? COLORS.source;
  const selectedNode = allNodes.find(node => node.id === selectedNodeId);
  const edges = useMemo(() => timelineEdges(frame, nodes), [frame, nodes]);
  return <div className="tdfg-timeline-composite">
    <div className="tdfg-timeline-toolbar">
      <div className="tdfg-detail-switches">
        {["perception", "prediction", "planning", "control"].filter(module => flowNodes.some(node => isMainFlowNode(node, module))).map(module => <label key={module}><input type="checkbox" checked={!!expanded[module]} onChange={event => setExpanded(current => ({ ...current, [module]: event.target.checked }))} />{MODULES[module]} {module === "perception" ? "主流程" : module === "control" ? "内部阶段" : "proc 主流程"} <span>{flowNodes.filter(node => isMainFlowNode(node, module)).length}</span></label>)}
        <label><input type="checkbox" checked={showEdges} onChange={event => setShowEdges(event.target.checked)} />消息依赖连线</label>
      </div>
      <Dropdown label="时间轴缩放" showLabel value={zoom} choices={["1", "2", "4", "8"]} choiceLabels={{ 1: "适合宽度", 2: "2×", 4: "4×", 8: "8×" }} onChange={setZoom} />
    </div>
    <div className="tdfg-legend">{Object.entries(MODULES).filter(([key]) => key !== "source").map(([key, label]) => <span key={key}><i style={{ background: COLORS[key] }} />{label}</span>)}<span><i className="tdfg-deadline-key" />Deadline miss</span><span className="tdfg-legend-note">实线：消息血缘 · 虚线：代理 / 主流程投影与观测顺序</span></div>
    {flowNodes.some(isPerceptionOverview) && <p className="tdfg-overview-definition">Perception总览是P1入口到Fusion输出的整链路跨度。其代理deadline取下一P1入口；超出该更新边界标记“代理MISS”，不是Apollo正式安全时限。</p>}
    <p className="tdfg-overview-definition">时间原点：LiDAR source time（传感器生成时间）。</p>
    {!nodes.length ? <div className="tdfg-empty">该源帧没有可展示的应用节点。</div> : <div className="tdfg-timeline-scroller" tabIndex={0} aria-label="TDFG 时间线，可横向滚动">
      <div className="tdfg-timeline-grid" style={{ gridTemplateColumns: `255px minmax(${plotWidth}px, 1fr)` }}>
        <div className="tdfg-time-label">节点 / 实际 TID</div>
        <div className="tdfg-ruler" style={{ width: plotWidth }}>{Array.from({ length: 9 }, (_, i) => <span key={i} style={{ left: x(minimum + span * i / 8) }}>{(minimum + span * i / 8).toFixed(span > 100 ? 0 : 1)}</span>)}<small>ms</small></div>
        <div className="tdfg-label-column">{nodes.map(node => <button type="button" className={`tdfg-row-label ${node.kind === "stage" || isMainFlowNode(node, "perception") ? "is-internal" : ""} ${isOverviewNode(node) ? "is-overview" : ""} ${selectedNodeId === node.id ? "is-selected" : ""}`} key={node.id} data-node-id={node.id} data-row-kind={isOverviewNode(node) ? "overview" : "detail"} onClick={() => selectNode(node.id)} title={`${shortLabel(node)} · ${endpointLabel(node)}`}><span><i style={{ background: color(node) }} />{shortLabel(node)}</span><small>{isPerceptionOverview(node) ? "下一P1入口 · 代理deadline" : node.kind === "source" ? "传感器生成时间" : node.tid ? `TID ${node.tid}${isOverviewNode(node) ? " · proc总览" : ""}` : moduleName(node)}</small></button>)}</div>
        <div className="tdfg-plot" style={{ width: plotWidth, height: plotHeight }}>
          <svg className="tdfg-connections" width={plotWidth} height={plotHeight} aria-hidden="true"><defs><marker id="tdfg-arrow" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse"><path d="M 0 0 L 10 5 L 0 10 z" fill="currentColor" /></marker></defs>
            {Array.from({ length: 9 }, (_, i) => <line key={`grid-${i}`} className="tdfg-grid-line" x1={x(minimum + span * i / 8)} x2={x(minimum + span * i / 8)} y1={0} y2={plotHeight} />)}
            {showEdges && edges.map((edge, index) => { const a = nodes[rowMap.get(edge.source)], b = nodes[rowMap.get(edge.target)]; if (!numeric(edge.source_ms) || !numeric(edge.target_ms)) return null; const x1 = x(edge.source_ms), y1 = rowMap.get(a.id) * rowHeight + 19, x2 = x(edge.target_ms), y2 = rowMap.get(b.id) * rowHeight + 19; return <path key={`${edge.source}-${edge.target}-${index}`} data-source={edge.source} data-target={edge.target} data-relation={edge.relation} className={`tdfg-edge ${edge.verified && !edge.projected && a.kind !== "source" ? "" : "is-proxy"}`} d={`M${x1},${y1} C${x1 + 16},${y1} ${x2 - 16},${y2} ${x2},${y2}`} markerEnd="url(#tdfg-arrow)"><title>{edge.relation === "OBSERVED_ORDER" ? "同proc线程的主流程观测顺序" : edge.projected ? "消息血缘投影到子节点泳道；保留原始发布与输入时刻" : edge.evidence}</title></path>; })}
          </svg>
          {nodes.map((node, i) => { const start = numeric(node.start_ms) ? x(node.start_ms) : null; const end = numeric(node.end_ms) ? x(node.end_ms) : start; const width = start !== null ? Math.max(4, end - start) : 0; const mainStage = node.kind === "stage" && ["prediction", "planning"].includes(baseModule(node)); const outsideDuration = (mainStage || isOverviewNode(node) || node.kind === "control" && node.deadline_miss === true) && width <= 90; const late = node.deadline_miss === true; const deadlineCompletion = node.deadline_completion_ms ?? node.end_ms; return <div className={`tdfg-time-row ${isOverviewNode(node) ? "is-overview" : ""} ${selectedNodeId === node.id ? "is-selected" : ""}`} style={{ top: i * rowHeight, height: rowHeight }} key={node.id}>
            {start !== null ? <><button type="button" className={`tdfg-bar ${node.kind === "source" ? "is-source-point" : ""} ${node.kind === "stage" ? "is-internal" : ""} ${late ? "is-late" : ""} ${node.status === "input_to_writer_proxy" ? "is-proxy" : ""}`} style={{ left: start, width, backgroundColor: color(node) }} title={`${shortLabel(node)}: ${ms(node.start_ms)} → ${ms(node.end_ms)}; ${endpointLabel(node)}; ${deadlineLabel(node)}`} onClick={() => selectNode(node.id)} aria-label={`${shortLabel(node)}，${ms(node.duration_ms)}，${deadlineLabel(node)}，查看节点证据`}><span>{width > (mainStage || isOverviewNode(node) ? 90 : 76) ? ms(node.duration_ms) : ""}</span></button>{node.kind === "source" && <span className="tdfg-source-time" style={{left:start + 10}}>Source time {ms(node.start_ms)}</span>}{outsideDuration && <span className="tdfg-duration-outside" style={start + width + 100 <= plotWidth ? {left:start + width + 6} : {left:Math.max(0,start - 6),transform:"translateX(-100%)"}}>{ms(node.kind === "control" ? node.execution_ms : node.duration_ms)}</span>}</> : <span className="tdfg-unavailable">{node.kind === "source" ? `Header ${node.source_timestamp_ns} ns · 未对齐/覆盖外` : "时间端点不可用"}</span>}
            {numeric(node.deadline_ms) && <span className={`tdfg-deadline ${late ? "is-late" : ""}`} style={{ left: x(node.deadline_ms) }} title={`Deadline ${ms(node.deadline_ms)}; ${node.deadline_policy_id}; ${deadlineLabel(node)}`}><span>{late ? "Deadline · MISS" : "Deadline"}</span></span>}
            {late && numeric(node.deadline_ms) && numeric(deadlineCompletion) && <span className="tdfg-overrun" style={{ left: x(node.deadline_ms), width: Math.max(2, x(deadlineCompletion) - x(node.deadline_ms)) }} />}
          </div>; })}
        </div>
      </div>
    </div>}
    <div className="tdfg-timeline-caption">总览显示模块自身的Deadline；子节点只显示自身已配置的Deadline。模块与节点Miss分别计数，Prediction/Planning主流程按下一次输入就绪代理边界判定；Control按proc_enter→proc_exit超过10 ms标记。未配置的节点不显示时限标记。总览条不参与依赖连线；proc内虚线表示观测顺序。时间原点为LiDAR source time。</div>
    <NodeInspector node={selectedNode} close={() => setSelectedNodeId(null)} />
  </div>;
}

function FrameDetails({ frame, onSelectNode }) {
  const uses = frame.control_uses ?? [];
  const nodes = frame.nodes ?? [];
  return <>
    <div className="tdfg-frame-summary" data-reviewed-rows>
      <div><span>端到端时延</span><strong>{ms(frame.physical_e2e_ms)}</strong></div>
      <div><span>Control 轨迹选中次数</span><strong>{frame.control_use_count ?? 0}</strong></div>
      <div><span>已验证求解次数</span><strong>{frame.verified_control_solve_count ?? 0}</strong></div>
      <div><span>Planning 输出</span><strong>{frame.planning_output_count ?? 0}</strong></div>
      <div><span>模块总览 Miss / 子节点自身 Miss</span><strong>{nodes.filter(n=>isOverviewNode(n)&&n.deadline_miss===true).length} / {nodes.filter(n=>!isOverviewNode(n)&&n.deadline_miss===true).length}</strong></div>
    </div>
    <Timeline key={frame.id} frame={frame} onSelectNode={onSelectNode} />
    <details className="tdfg-detail-table"><summary>Planning 各条轨迹的复用计数（{frame.planning_outputs?.length ?? 0} 条）</summary><div className="tdfg-table-scroller"><table><thead><tr><th>轨迹序号</th><th>Control 选中次数</th><th>已验证求解</th><th>额外读取复用</th><th>计数覆盖</th></tr></thead><tbody>{(frame.planning_outputs ?? []).map(output => <tr key={output.id}><td>{output.sequence}</td><td>{output.control_use_count}</td><td>{output.verified_solve_count}</td><td>{output.additional_reuses}</td><td>{output.reuse_count_status === "complete_observed_contiguous_block" ? "观测连续且已见替换轨迹" : "仅观测下界 / 存在缺口"}</td></tr>)}</tbody></table></div></details>
    <details className="tdfg-detail-table"><summary>Control 逐次选中轨迹与求解证据（{uses.length} 次）</summary><div className="tdfg-table-scroller"><table><thead><tr><th>轨迹 / 序号</th><th>读取次序</th><th>相对选中时间</th><th>原始选中 ns</th><th>实际 TID</th><th>已验证求解</th><th>求解原始开始 ns</th></tr></thead><tbody>{uses.map((use, i) => <tr key={use.id ?? i}><td>{use.sequence ?? use.planning_message_id ?? "—"}</td><td>{use.is_first ? "首次" : `第 ${use.use_index ?? i + 1} 次（复用）`}</td><td>{ms(use.start_ms)}</td><td className="tdfg-mono">{use.start_ns ?? "不可用"}</td><td>{use.tid ?? "未知"}</td><td>{use.verified_solve ? "是" : "未匹配"}</td><td className="tdfg-mono">{use.solve_start_ns ?? "不可用"}</td></tr>)}</tbody></table>{!uses.length && <div className="tdfg-empty">未观测到 Control 选中该源帧对应的 Planning 轨迹。</div>}</div></details>
    <details className="tdfg-detail-table"><summary>全部节点与原始纳秒端点（{nodes.length} 个）</summary><div className="tdfg-table-scroller"><table><thead><tr><th>模块 / 节点</th><th>TID</th><th>原始开始 ns</th><th>原始结束 ns</th><th>区间时长</th><th>区间口径</th><th>Deadline</th><th>Slack</th><th>判定</th><th>来源</th></tr></thead><tbody>{nodes.map(node => <tr key={node.id}><td>{node.module}<br /><strong>{shortLabel(node)}</strong></td><td>{node.tid ?? "—"}</td><td className="tdfg-mono">{node.start_ns ?? "不可用"}</td><td className="tdfg-mono">{node.end_ns ?? "不可用"}</td><td>{ms(node.duration_ms)}</td><td>{endpointLabel(node)}</td><td>{ms(node.deadline_ms)}</td><td>{ms(node.signed_slack_ms)}</td><td className={node.deadline_miss ? "tdfg-bad" : ""}>{deadlineLabel(node)}</td><td><details><summary>查看</summary><pre>{JSON.stringify(node.source ?? {}, null, 2)}</pre></details></td></tr>)}</tbody></table></div></details>
    {!!frame.issues?.length && <details className="tdfg-detail-table"><summary>该帧覆盖与关联问题（{frame.issues.length} 项）</summary><pre className="tdfg-issue-data">{JSON.stringify(frame.issues, null, 2)}</pre></details>}
  </>;
}

export function DashboardContent() {
  const { queries, title } = useDataApp();
  const frames = queries?.runtime_frames?.rows ?? [];
  const metadataPayload = queries?.runtime_metadata?.rows?.[0]?.payload;
  const metadata = useMemo(() => parseMetadata(queries), [metadataPayload]);
  const [metric, setMetric] = useState("physical_e2e_ms");
  const [population, setPopulation] = useState("all");
  const [search, setSearch] = useState("");
  const [selectedId, setSelectedId] = useState(null);
  const [selectedRecordNode, setSelectedRecordNode] = useState(null);
  const detailRef = useRef(null);
  const scopedFrames = useMemo(() => frames.filter(frame => population === "all" || (population === "consumed" && frame.control_use_count > 0) || (population === "unconsumed" && !(frame.control_use_count > 0)) || (population === "miss" && frame.miss_count > 0)), [frames, population]);
  const searchFrames = useMemo(() => { const value = search.trim().toLowerCase(); return scopedFrames.filter(frame => {
    if (!value) return true;
    if (/^f\d+$/.test(value)) return (frame.prediction_frame_indices ?? []).includes(Number(value.slice(1)));
    if (/^s\d+$/.test(value)) return frame.source_index === Number(value.slice(1));
    return String(frame.source_index).includes(value) || (frame.prediction_frame_indices ?? []).some(index => String(index).includes(value)) || String(frame.source_trace_id ?? "").toLowerCase().includes(value);
  }); }, [scopedFrames, search]);
  const selectedRawFrame = scopedFrames.find(frame => frame.id === selectedId) ?? scopedFrames.find(frame => frame.prediction_frame_indices?.includes(665)) ?? scopedFrames[0];
  const nodeCodec = metadata.metadata?.codec ?? metadata.codec;
  const selectedFrame = useMemo(() => decodeFrame(selectedRawFrame, nodeCodec), [selectedRawFrame, nodeCodec]);
  const businessRows = queries?.runtime_record_business?.rows ?? [];
  const businessById = useMemo(() => new Map(businessRows.map(row => [row.frame_id, row])), [businessRows]);
  const business = businessById.get(selectedFrame?.id);
  const laneRows = queries?.runtime_lane_map?.rows ?? [];
  const selectRecordNode = node => {
    let current = node;
    while (current?.parent_id) current = selectedFrame.nodes.find(item => item.id === current.parent_id) ?? { ...current, parent_id: null };
    setSelectedRecordNode({ frame_id: selectedFrame.id, node_id: current?.original_id ?? current?.id });
  };
  const plotRows = useMemo(() => scopedFrames.filter(frame => numeric(frame[metric])).map(frame => ({ id: frame.id, frame: frameName(frame), prediction_frames: predictionNames(frame), source_index: frame.source_index, response_ms: Number(frame[metric]), miss_count: frame.miss_count, control_use_count: frame.control_use_count })), [scopedFrames, metric]);
  const sortedValues = useMemo(() => plotRows.map(row => row.response_ms).sort((a, b) => a - b), [plotRows]);
  const stats = useMemo(() => ({ P50: percentile(sortedValues, .5), P95: percentile(sortedValues, .95), P99: percentile(sortedValues, .99), 最大值: sortedValues.at(-1) ?? null }), [sortedValues]);
  const consumed = scopedFrames.filter(frame => frame.control_use_count > 0).length;
  const selectFrame = id => { setSelectedId(id); requestAnimationFrame(() => detailRef.current?.scrollIntoView({ behavior: "smooth", block: "start" })); };
  const runName = metadata.run?.run_id ?? metadata.run?.id ?? (typeof metadata.run === "string" ? metadata.run : "当前 run");
  return <article className="tdfg-dashboard">
    <h1 className="tdfg-accessible-title">{title ?? "Apollo 运行时帧链路"}</h1>
    <div className="tdfg-run-line"><span className="tdfg-run-badge">{runName}</span><span>{frames.length.toLocaleString()} 个 LiDAR 源帧</span><span>应用打点 · record 血缘</span></div>
    <Section id="tdfg-response-section" title="端到端时延">
      <DataComponent id="runtime-response-scatter" queryId="runtime_frames" title={metric === "physical_e2e_ms" ? "端到端时延（Source→首次Control）" : "LiDAR 入口→Control 首次选中轨迹（代理）"} variant="card" kind="custom" displayRows={plotRows} sourceRows={scopedFrames}
        description="每个散点对应一帧源点云；仅绘制起止端点可判定的实际观测。分位数采用样本线性插值（与 numpy 默认一致）。未消费与端点缺失的源帧保留在账本，不补零。"
      ><div className="tdfg-response-controls"><Dropdown label="响应口径" showLabel value={metric} choices={["physical_e2e_ms", "ingress_to_control_ms"]} choiceLabels={{ ingress_to_control_ms: "LiDAR 入口→首次 Control（代理）", physical_e2e_ms: "Sensor 生成→首次 Control（物理）" }} onChange={setMetric} /><Dropdown label="源帧范围" showLabel value={population} choices={["all", "consumed", "unconsumed", "miss"]} choiceLabels={{ all: "全部源帧", consumed: "已被 Control 选中", unconsumed: "未被 Control 选中", miss: "含已判定 Miss" }} onChange={setPopulation} /></div><div className="tdfg-stat-strip" data-reviewed-rows><div><span>可判定源帧</span><strong>{plotRows.length}<small> / {scopedFrames.length}</small></strong></div>{Object.entries(stats).map(([name, value]) => <div key={name}><span>{name}</span><strong>{ms(value)}</strong></div>)}</div>{plotRows.length ? <ResponseScatter rows={plotRows} stats={stats} selectedId={selectedFrame?.id} onSelect={selectFrame} /> : <div className="tdfg-chart-unavailable" role="status"><strong>{metric === "physical_e2e_ms" ? "端到端时延不可用" : "当前范围没有可判定的响应端点"}</strong><span>{metric === "physical_e2e_ms" ? "当前源帧缺少可用的source time映射或实际Control选中端点，保留为NA。" : "这些源帧仍可在下方选择并检查已观测的节点与中断位置。"}</span></div>}<div className="tdfg-chart-footnote"><span>Control 已选中 {consumed} 帧 · 未选中 {scopedFrames.length - consumed} 帧 · 红色点含已判定 Miss</span><span>单击散点直接查看 TDFG · S = 源帧序号 · F = Prediction 帧号</span></div>
      </DataComponent>
    </Section>
    <div ref={detailRef} className="tdfg-detail-anchor"><Section id="tdfg-detail-section" title="逐帧 Runtime TDFG">
      <DataComponent id="runtime-frame-tdfg" queryId="runtime_frames" kind="custom" title={selectedFrame ? `${frameName(selectedFrame)}${predictionNames(selectedFrame) ? ` · Prediction ${predictionNames(selectedFrame)}` : ""} · 完整消息链` : "源帧消息链与节点时间"} variant="card" sourceRows={selectedRawFrame ? [selectedRawFrame] : []} displayRows={selectedFrame ? [selectedFrame] : []}
        description="按源帧聚合所有已关联Prediction与Planning分支。Prediction/Planning只显示proc同线程的第一层打点阶段，重复实例分别保留；每个Control节点代表local_view选中轨迹，求解由匹配的solve证据另行确认。"
      ><div className="tdfg-frame-controls"><label className="tdfg-search"><span>搜索 S / F</span><input aria-label="搜索源帧 S 或 Prediction 帧 F" value={search} onChange={event => setSearch(event.target.value)} placeholder="F665 / S665" /></label><label className="tdfg-native-select"><span>选择源帧</span><select aria-label="选择源帧" value={searchFrames.some(frame => frame.id === selectedFrame?.id) ? selectedFrame?.id : ""} onChange={event => selectFrame(event.target.value)}><option value="" disabled>{searchFrames.length ? "请选择匹配源帧" : "没有匹配源帧"}</option>{searchFrames.map(frame => <option key={frame.id} value={frame.id}>{frameName(frame)}{predictionNames(frame) ? ` (${predictionNames(frame)})` : ""} · {frame.control_use_count > 0 ? ms(frame.physical_e2e_ms) : "未消费"}{frame.miss_count ? ` · ${frame.miss_count} Miss` : ""}</option>)}</select></label></div>{selectedFrame ? <FrameDetails key={selectedFrame.id} frame={selectedFrame} onSelectNode={selectRecordNode} /> : <div className="tdfg-empty">尚未载入源帧账本。</div>}</DataComponent>
    </Section></div>
    {selectedFrame && <RecordBusinessPanel key={selectedFrame.id} frame={selectedFrame} business={business} lanes={laneRows} selectedNodeId={selectedRecordNode?.frame_id === selectedFrame.id ? selectedRecordNode.node_id : null} />}
    <DataComponent id="runtime-evidence-definitions" queryId="runtime_metadata" title="时间、deadline 与覆盖口径" kind="custom" variant="plain" sourceRows={queries?.runtime_metadata?.rows ?? []} displayRows={queries?.runtime_metadata?.rows ?? []}>
      <details className="tdfg-methods"><summary>查看统计口径与当前 run 审计</summary><div><p>端到端时延从LiDAR source time计算到首次实际Control轨迹选中事件。按用户指定，source header记录为传感器生成时间；原始header、时钟转换和同步依据保留在数据详情中。</p><p>Prediction 的已验证策略使用完整 Fusion 输出流中的下一份真实输出。其他节点仅使用实际配置的策略；未配置的阶段保留 NA，不继承父节点 deadline。Miss 按完成时刻严格晚于 deadline 判断。</p><pre>{JSON.stringify({ definitions: metadata.definitions, summary: metadata.summary }, null, 2)}</pre></div></details>
    </DataComponent>
  </article>;
}
