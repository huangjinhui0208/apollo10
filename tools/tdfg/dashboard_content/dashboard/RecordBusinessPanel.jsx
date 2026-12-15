import React, { useEffect, useMemo, useState } from "react";
import { ChartMark, ChartTooltip, DataComponent, Dropdown, EvidenceChart } from "../../data-app-public.jsx";
import { sceneLayers } from "./sceneGeometry.mjs";
import "./recordBusiness.css";

const BLUE = "#477eb6", PURPLE = "#8c6bb1", ORANGE = "#d18b38", RED = "#cf5b55";
const QUERY = "runtime_record_business";
const finite = value => value !== null && value !== undefined && Number.isFinite(Number(value));
const number = value => finite(value) ? Number(value) : null;
const fmt = (value, unit = "", digits = 2) => finite(value) ? `${Number(value).toFixed(digits)}${unit ? ` ${unit}` : ""}` : "不可用";
const xy = point => point && finite(point.x) && finite(point.y);
const decisionLabels = { cruise: "巡航", stop: "停车", emergency_stop: "紧急停车", mission_complete: "任务完成", not_ready: "未就绪", ignore: "忽略", follow: "跟随", yield: "让行", overtake: "超越", nudge: "避让", avoid: "避障" };
const decisionText = types => Array.isArray(types) && types.length ? types.map(type => decisionLabels[type] ?? type).join("、") : "不可用";
const controlLabel = control => `Control ${control.control_sequence ?? "—"} · ${fmt(control.selection_ms, "ms")} · 第 ${control.use_index ?? "—"} 次读取${control.trajectory_identity_verified === false ? " · debug 轨迹不一致" : ""}`;

function pathSegments(points, project, accept = () => true) {
  const paths = [];
  let current = [];
  for (const point of points ?? []) {
    if (xy(point) && accept(point)) current.push(project(point));
    else if (current.length) { paths.push(current); current = []; }
  }
  if (current.length) paths.push(current);
  return paths.map(path => path.map(([x, y], index) => `${index ? "L" : "M"}${x.toFixed(2)},${y.toFixed(2)}`).join(" "));
}

function obstaclePolygon(obstacle) {
  const polygon = (obstacle.polygon ?? []).filter(point => Array.isArray(point) && finite(point[0]) && finite(point[1])).map(([x, y]) => ({ x: Number(x), y: Number(y) }));
  if (polygon.length >= 3) return polygon;
  if (!xy(obstacle) || !finite(obstacle.length) || !finite(obstacle.width) || !finite(obstacle.theta)) return [];
  const cosine = Math.cos(Number(obstacle.theta)), sine = Math.sin(Number(obstacle.theta));
  return [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([longitudinal, lateral]) => {
    const x = longitudinal * Number(obstacle.length) / 2, y = lateral * Number(obstacle.width) / 2;
    return { x: Number(obstacle.x) + cosine * x - sine * y, y: Number(obstacle.y) + sine * x + cosine * y };
  });
}

function ScenePlot({ business, plan, control, obstacles, selectedObstacle, onSelectObstacle, viewport, showObstacles, showPredictions, lanes, showLanes, showLaneIds }) {
  const layers = sceneLayers(business, plan, control, obstacles);
  const { verified, ego, target } = layers;
  const allPlanPoints = layers.planningPoints;
  const anchor = allPlanPoints.find(point => xy(point) && finite(point.t) && Number(point.t) >= 0) ?? allPlanPoints.find(xy);
  const trajectories = layers.trajectories.filter(trajectory => selectedObstacle === "all" || String(trajectory.id) === selectedObstacle);
  const visibleObstacles = showObstacles ? layers.obstacles.filter(obstacle => selectedObstacle === "all" || String(obstacle.id) === selectedObstacle) : [];
  const selectedGeometry = visibleObstacles.filter(obstacle => String(obstacle.id) === selectedObstacle).flatMap(obstacle => [obstacle, ...obstaclePolygon(obstacle)]).filter(xy);
  const forecastGeometry = showPredictions ? trajectories.flatMap(trajectory => trajectory.points ?? []).filter(xy) : [];
  const geometry = [...allPlanPoints.filter(xy), ...visibleObstacles.flatMap(obstacle => [obstacle, ...obstaclePolygon(obstacle)]).filter(xy), ...forecastGeometry, ...[ego, target].filter(xy)];
  const origin = anchor ?? ego ?? geometry[0];
  if (!layers.hasMatchedRecord) return <div className="rb-empty rb-scene-unavailable"><strong>当前源帧没有可匹配的 Record</strong><span>请选择打点与 Record 共同覆盖的源帧；未匹配的数据不补画。</span></div>;
  if (!origin || !geometry.length) return <div className="rb-empty rb-scene-unavailable"><strong>没有可绘制的 XY 坐标</strong><span>本帧已匹配的 Record 没有通过检查的空间点；空轨迹、缺失值和不可用图层保留原样，业务摘要与 Control 数值仍可查看。</span></div>;
  if (!verified) return <div className="rb-empty rb-scene-unavailable"><strong>空间叠加尚不可用</strong><span>需要当前数据的公共 map 坐标及空间对齐验证，才能叠加障碍物、预测、规划与 Control 目标点。</span></div>;
  const relevant = viewport === "selected" && selectedObstacle !== "all" ? [...allPlanPoints.filter(xy), ...selectedGeometry, ...forecastGeometry, ...[ego, target].filter(xy)] : geometry;
  const extent = viewport === "near" ? { minX: Number(origin.x) - 50, maxX: Number(origin.x) + 50, minY: Number(origin.y) - 50, maxY: Number(origin.y) + 50 } : {
    minX: Math.min(...relevant.map(point => Number(point.x))), maxX: Math.max(...relevant.map(point => Number(point.x))), minY: Math.min(...relevant.map(point => Number(point.y))), maxY: Math.max(...relevant.map(point => Number(point.y)))
  };
  const width = 760, height = 420, left = 55, right = 22, top = 22, bottom = 39;
  const rangeX = Math.max(10, extent.maxX - extent.minX) * (viewport === "near" ? 1 : 1.12);
  const rangeY = Math.max(10, extent.maxY - extent.minY) * (viewport === "near" ? 1 : 1.12);
  const scale = Math.min((width - left - right) / rangeX, (height - top - bottom) / rangeY);
  const centerX = (extent.minX + extent.maxX) / 2, centerY = (extent.minY + extent.maxY) / 2;
  const lowX = centerX - (width - left - right) / (2 * scale), highX = centerX + (width - left - right) / (2 * scale);
  const lowY = centerY - (height - top - bottom) / (2 * scale), highY = centerY + (height - top - bottom) / (2 * scale);
  const project = point => [left + (Number(point.x) - lowX) * scale, top + (highY - Number(point.y)) * scale];
  const inside = point => xy(point) && Number(point.x) >= lowX && Number(point.x) <= highX && Number(point.y) >= lowY && Number(point.y) <= highY;
  const referenceIds = new Set(plan?.summary?.reference_lane_ids ?? []);
  const targetIds = new Set(plan?.summary?.target_lane_ids ?? []);
  const visibleLanes = showLanes ? lanes.filter(lane => lane.bbox && lane.bbox[0] <= highX && lane.bbox[2] >= lowX && lane.bbox[1] <= highY && lane.bbox[3] >= lowY) : [];
  const laneLabels = [];
  if (showLaneIds) for (const lane of visibleLanes.filter(item => referenceIds.has(item.id) || targetIds.has(item.id))) {
    const points = (lane.centerline ?? []).flat().filter(inside);
    if (!points.length) continue;
    const [x, y] = project(points[Math.floor(points.length / 2)]);
    const label = { lane, x: Math.max(left + 4, Math.min(width - right - 155, x)), y: Math.max(top + 18, Math.min(height - bottom - 8, y - 5)) };
    while (laneLabels.some(other => Math.abs(other.x - label.x) < 145 && Math.abs(other.y - label.y) < 16) && label.y > top + 34) label.y -= 16;
    laneLabels.push(label);
  }
  const outsideObstacleCount = visibleObstacles.filter(obstacle => xy(obstacle) && !inside(obstacle)).length;
  const outsidePlanningCount = allPlanPoints.filter(point => xy(point) && !inside(point)).length;
  return <>
    <div className="rb-scene-scroll"><div className="rb-scene" data-chart-interaction-root data-reviewed-rows>
      <svg viewBox={`0 0 ${width} ${height}`} width="100%" height="100%" preserveAspectRatio="xMidYMid meet" role="img" aria-label="世界 map XY 等比例场景；规划参考点仅作平移原点">
        <defs><clipPath id="rb-scene-clip"><rect x={left} y={top} width={width - left - right} height={height - top - bottom} /></clipPath></defs>
        {Array.from({ length: 6 }, (_, index) => { const worldX = lowX + (highX - lowX) * index / 5, screenX = project({ x: worldX, y: lowY })[0]; return <g key={`x-${index}`}><line className="rb-scene-grid" x1={screenX} x2={screenX} y1={top} y2={height - bottom} /><text className="rb-axis-label" x={screenX} y={height - bottom + 18} textAnchor="middle">{(worldX - Number(origin.x)).toFixed(0)}</text></g>; })}
        {Array.from({ length: 5 }, (_, index) => { const worldY = lowY + (highY - lowY) * index / 4, screenY = project({ x: lowX, y: worldY })[1]; return <g key={`y-${index}`}><line className="rb-scene-grid" x1={left} x2={width - right} y1={screenY} y2={screenY} /><text className="rb-axis-label" x={left - 9} y={screenY + 3} textAnchor="end">{(worldY - Number(origin.y)).toFixed(0)}</text></g>; })}
        <text className="rb-axis-label" x={left} y={12}>map ΔY (m)</text><text className="rb-axis-label" x={width - right} y={height - 3} textAnchor="end">map ΔX (m)</text>
        <g clipPath="url(#rb-scene-clip)">
          {visibleLanes.map(lane => <g key={lane.id} data-lane-id={lane.id} className={`rb-map-lane ${referenceIds.has(lane.id) ? "is-reference" : ""} ${targetIds.has(lane.id) ? "is-target" : ""}`}>
            {["left_boundary", "right_boundary", "centerline"].map(kind => (lane[kind] ?? []).flatMap((segment, segmentIndex) => pathSegments(segment, project).map((path, part) => <path key={`${kind}-${segmentIndex}-${part}`} className={kind === "centerline" ? "rb-lane-centerline" : "rb-lane-boundary"} d={path} />)))}
          </g>)}
          {showPredictions && trajectories.map((trajectory, index) => <g key={`${trajectory.id}-${trajectory.trajectory_index ?? index}`}>{pathSegments(trajectory.points, project).map((path, part) => <path className="rb-prediction-path" key={part} d={path} style={{ opacity: selectedObstacle === "all" ? .38 : .78 }}><title>障碍物 {trajectory.id} · 预测 {trajectory.trajectory_index ?? index} · 概率 {fmt(trajectory.probability, "", 3)}</title></path>)}</g>)}
          {visibleObstacles.map((obstacle, index) => { const polygon = obstaclePolygon(obstacle); return polygon.length ? <polygon key={`${obstacle.id}-${index}`} className={`rb-obstacle-shape ${String(obstacle.id) === selectedObstacle ? "is-selected" : ""}`} points={polygon.map(point => project(point).join(",")).join(" ")} /> : null; })}
          {pathSegments(allPlanPoints, project, point => finite(point.t) && Number(point.t) < 0).map((path, index) => <path key={`past-${index}`} d={path} className="rb-planning-path is-past" />)}
          {pathSegments(allPlanPoints, project, point => finite(point.t) && Number(point.t) >= 0).map((path, index) => <path key={`future-${index}`} d={path} className="rb-planning-path" />)}
          {anchor && (() => { const [x, y] = project(anchor); return <g className="rb-plan-anchor"><path d={`M${x - 5},${y} H${x + 5} M${x},${y - 5} V${y + 5}`} /><title>规划参考点，t={fmt(anchor.t, "s")}；非实时自车位置</title></g>; })()}
          {ego && (() => { const [x, y] = project(ego); return <g><circle className="rb-ego-point" cx={x} cy={y} r="4.5" /><title>所选 Control 反馈位置 ({fmt(ego.x)}, {fmt(ego.y)})</title></g>; })()}
          {target && (() => { const [x, y] = project(target); return <g><path className="rb-control-target" d={`M${x},${y - 6} L${x + 6},${y} L${x},${y + 6} L${x - 6},${y} Z`} /><title>所选 Control 横向控制目标点；非实际车位</title></g>; })()}
        </g>
      </svg>
      {laneLabels.map(({lane, x, y}) => <ChartMark key={lane.id} className="rb-lane-label" style={{left:`${x / width * 100}%`,top:`${y / height * 100}%`}} aria-label={`车道 ${lane.id}，道路 ${lane.road_id}`} context={{kind:"chart",chartType:"scatter",label:lane.id,row:lane}} tooltip={<ChartTooltip active label={lane.id} details={[{label:"道路ID",value:lane.road_id},{label:"当前参考线",value:referenceIds.has(lane.id)?"是":"否"},{label:"目标参考线",value:targetIds.has(lane.id)?"是":"否"}]} />}><span>{lane.id}</span></ChartMark>)}
      {visibleObstacles.filter(inside).map((obstacle, index) => { const [x, y] = project(obstacle); return <ChartMark key={`${obstacle.id}-${index}`} className={`rb-obstacle-mark ${String(obstacle.id) === selectedObstacle ? "is-selected" : ""}`} style={{ left: `${x / width * 100}%`, top: `${y / height * 100}%` }} aria-label={`选择障碍物 ${obstacle.id}`} context={{ kind: "chart", chartType: "scatter", label: `障碍物 ${obstacle.id}`, row: obstacle }} tooltip={<ChartTooltip active label={`障碍物 ${obstacle.id}`} details={[{ label: "类型", value: obstacle.type ?? "不可用" }, { label: "世界 XY", value: `${fmt(obstacle.x)}, ${fmt(obstacle.y)} m` }, { label: "速度 XY", value: `${fmt(obstacle.vx)}, ${fmt(obstacle.vy)} m/s` }, { label: "优先级", value: obstacle.priority ?? "不可用" }]} />} onClick={event => { event.preventDefault(); onSelectObstacle(String(obstacle.id)); }} />; })}
    </div></div>
    <div className="rb-scene-legend"><span><i style={{ background: BLUE }} />规划 t≥0</span><span><i className="is-dashed" style={{ borderColor: BLUE }} />规划 t&lt;0</span><span><i style={{ background: PURPLE }} />预测轨迹</span><span><i className="is-obstacle" />障碍物</span><span><i style={{ background: ORANGE }} />Control 目标 ◇ / 反馈位置 ○</span><span>+ 规划参考点</span></div>
    {showLanes && <div className="rb-scene-legend rb-lane-legend"><span><i className="rb-lane-key" />地图车道边界</span><span><i className="is-dashed rb-lane-key" />中心线</span><span><i className="is-dashed rb-reference-key" />Planning参考线涉及车道</span><span>视窗相交车道：{visibleLanes.length}；ID仅标注规划涉及的可见车道段</span></div>}
    <div className="rb-coordinate-note">等比例世界 XY，仅平移；原点 = {anchor ? "规划参考点" : ego ? "所选 Control 反馈位置" : "首个可用空间点"} ({fmt(origin.x)}, {fmt(origin.y)}) m。视窗 ΔX [{fmt(lowX - origin.x)}, {fmt(highX - origin.x)}] m · ΔY [{fmt(lowY - origin.y)}, {fmt(highY - origin.y)}] m。{outsideObstacleCount || outsidePlanningCount ? `视窗外：${outsideObstacleCount} 个障碍物中心、${outsidePlanningCount} 个规划点。` : ""}{target && !inside(target) ? "所选 Control 目标在视窗外。" : ""}</div>
  </>;
}

function MatchedMessages({ message, label }) {
  const messages = message?.messages;
  if (Array.isArray(messages) && messages.length) return <span>{label} record 匹配 {messages.filter(item => item.matched === true).length}/{messages.length} 条</span>;
  return <span>{label} {message?.matched === true ? "record 已匹配" : "record 未匹配"}</span>;
}

function ControlDetail({ control }) {
  if (!control) return <div className="rb-empty">没有关联的 Control 选择事件。</div>;
  const validDebug = control.record_matched === true && control.debug_values_valid !== false;
  const debug = value => validDebug ? value : null;
  const metrics = [
    ["轨迹序号", control.planning_sequence], ["本轨迹读取次序", control.use_index], ["选中时间", fmt(control.selection_ms, "ms")], ["完整 callback", fmt(control.callback_ms, "ms")],
    ["参考 / 实际速度", `${fmt(debug(control.speed_reference))} / ${fmt(debug(control.current_speed))} m/s`], ["速度误差", fmt(debug(control.speed_error), "m/s")], ["参考 / 实际加速度", `${fmt(debug(control.acceleration_reference))} / ${fmt(debug(control.current_acceleration))} m/s²`],
    ["油门 / 刹车", `${fmt(control.throttle)} / ${fmt(control.brake)} %`], ["方向盘指令", fmt(control.steering, "%")], ["横向 / 航向误差", `${fmt(debug(control.lateral_error), "m")} / ${fmt(debug(control.heading_error), "rad")}`],
    [control.trajectory_identity_verified === false ? "debug 目标世界 XY（旧轨迹）" : "目标世界 XY", `${fmt(debug(control.target_x))}, ${fmt(debug(control.target_y))} m`], ["反馈位置世界 XY", `${fmt(debug(control.ego_x))}, ${fmt(debug(control.ego_y))} m`], ["反馈时间差", fmt(control.feedback_delta_ms, "ms")],
    ["Callback 起止", `${fmt(control.callback_start_ms)} → ${fmt(control.callback_end_ms)} ms`], ["求解验证", control.verified_solve === true ? "已验证求解" : control.verified_solve === false ? "未验证求解" : "不可判定"], ["Deadline", control.miss === true ? "Miss" : control.miss === false ? "Meet" : "未配置 / 不可判定"]
  ];
  return <div className="rb-control-detail" data-reviewed-rows><div className="rb-control-detail-title"><strong>{controlLabel(control)}</strong><span className={control.record_matched ? "" : "rb-missing"}>{control.record_matched ? "record 已匹配" : "record 未匹配，业务值不可用"}</span></div>{control.trajectory_identity_verified === false && <p className="rb-identity-note">应用选中 Planning {control.planning_sequence ?? "—"}；Control debug 引用 Planning {control.record_planning_sequence ?? "—"}（不一致）。图上不叠加该 debug 目标点；命令曲线仍属于本次 callback。</p>}{control.debug_values_valid === false && <p className="rb-identity-note">未验证求解，速度、误差与目标调试量不可用；输出命令保留实际 record 值。</p>}<dl>{metrics.map(([label, value]) => <div key={label}><dt>{label}</dt><dd className={value === "Miss" ? "rb-miss-text" : ""}>{value ?? "不可用"}</dd></div>)}</dl></div>;
}

function ControlCurves({ controls, selectedControl, onSelect, sourceRows }) {
  const rows = useMemo(() => [...controls].filter(control => finite(control.selection_ms)).sort((a, b) => Number(a.selection_ms) - Number(b.selection_ms)).map(control => {
    const matched = control.record_matched === true, validDebug = matched && control.debug_values_valid !== false;
    return { node_id: control.node_id, selection_ms: Number(control.selection_ms), control_sequence: control.control_sequence, planning_sequence: control.planning_sequence, use_index: control.use_index, miss: control.miss, record_matched: matched,
      "参考速度 (m/s)": validDebug ? number(control.speed_reference) : null, "实际速度 (m/s)": validDebug ? number(control.current_speed) : null, "速度误差 (m/s)": validDebug ? number(control.speed_error) : null,
      "油门 (%)": matched ? number(control.throttle) : null, "刹车 (%)": matched ? number(control.brake) : null, "方向盘 (%)": matched ? number(control.steering) : null,
      "Miss · 实际速度": validDebug && control.miss === true ? number(control.current_speed) : null,
      "选中 Control · 速度": validDebug && control.node_id === selectedControl?.node_id ? number(control.current_speed) : null,
      "选中 Control · 油门": matched && control.node_id === selectedControl?.node_id ? number(control.throttle) : null };
  }), [controls, selectedControl?.node_id]);
  const actions = ({ row }) => [{ label: `查看 Control ${row.control_sequence ?? "本次执行"}`, onSelect: () => onSelect(row.node_id) }];
  const tooltip = ({ active, payload }) => { const row = payload?.[0]?.payload; if (!active || !row) return null; return <ChartTooltip active label={`Control ${row.control_sequence ?? "—"}`} details={[{ label: "LiDAR Source time 后选中", value: fmt(row.selection_ms, "ms") }, { label: "Planning / 读取次序", value: `${row.planning_sequence ?? "—"} / ${row.use_index ?? "—"}` }, ...payload.filter(item => finite(item.value)).map(item => ({ label: item.name, value: fmt(item.value) })), { label: "Deadline", value: row.miss === true ? "Miss" : row.miss === false ? "Meet" : "未配置 / 不可判定" }]} />; };
  const speedFields = ["参考速度 (m/s)", "实际速度 (m/s)", "速度误差 (m/s)", ...(rows.some(row => finite(row["Miss · 实际速度"])) ? ["Miss · 实际速度"] : []), ...(rows.some(row => finite(row["选中 Control · 速度"])) ? ["选中 Control · 速度"] : [])];
  const commandFields = ["油门 (%)", "刹车 (%)", "方向盘 (%)", ...(rows.some(row => finite(row["选中 Control · 油门"])) ? ["选中 Control · 油门"] : [])];
  const common = { type: "line", x: "selection_ms", xLabel: "LiDAR Source time 后的 Control 选中时间 (ms)", valueDecimals: 3, stackable: false, rightAxisFields: [], startAtZero: true };
  return <div className="rb-control-charts">
    <div className="rb-speed-slot">{!rows.some(row => speedFields.some(field => finite(row[field]))) && <div className="rb-plot-empty" role="status">速度与误差不可用<br />本范围没有已验证求解的有效 debug 数据</div>}<EvidenceChart id="runtime-record-control-speed" queryId={QUERY} title="Control 速度与速度误差" kind="chart" variant="plain" spec={{ ...common, y: speedFields[0], fields: speedFields, yLabel: "m/s", dashedFields: ["参考速度 (m/s)"], colors: { "参考速度 (m/s)": BLUE, "实际速度 (m/s)": ORANGE, "速度误差 (m/s)": PURPLE, "Miss · 实际速度": RED, "选中 Control · 速度": "var(--text)" } }} rows={rows} sourceRows={sourceRows} height={250} chartOptions={{ getMarkActions: actions, tooltipContent: tooltip }} /></div>
    <EvidenceChart id="runtime-record-control-commands" queryId={QUERY} title="Control 执行命令" kind="chart" variant="plain" spec={{ ...common, y: commandFields[0], fields: commandFields, yLabel: "%", colors: { "油门 (%)": ORANGE, "刹车 (%)": PURPLE, "方向盘 (%)": BLUE, "选中 Control · 油门": "var(--text)" } }} rows={rows} sourceRows={sourceRows} height={250} chartOptions={{ getMarkActions: actions, tooltipContent: tooltip }} />
  </div>;
}

export function RecordBusinessPanel({ frame, business, selectedNodeId, lanes = [] }) {
  const plans = business?.planning ?? [], controls = business?.controls ?? [];
  const [selectedPlanId, setSelectedPlanId] = useState(plans[0]?.node_id ?? "");
  const [selectedControlId, setSelectedControlId] = useState(controls[0]?.node_id ?? "");
  const [selectedObstacle, setSelectedObstacle] = useState("all");
  const [showObstacles, setShowObstacles] = useState(true), [showPredictions, setShowPredictions] = useState(true);
  const [showLanes, setShowLanes] = useState(true), [showLaneIds, setShowLaneIds] = useState(true);
  const [viewport, setViewport] = useState("all");
  const sourceRows = business ? [{ frame_id: frame?.id ?? business.frame_id, ...business }] : [];
  useEffect(() => {
    const control = controls.find(item => item.node_id === selectedNodeId);
    if (control) { setSelectedControlId(control.node_id); setSelectedPlanId(control.planning_node_id); return; }
    const plan = plans.find(item => item.node_id === selectedNodeId);
    if (plan) { setSelectedPlanId(plan.node_id); setSelectedControlId(controls.find(item => item.planning_node_id === plan.node_id)?.node_id ?? ""); }
  }, [selectedNodeId, business]);
  const plan = plans.find(item => item.node_id === selectedPlanId) ?? plans[0];
  const selectedControl = controls.find(item => item.node_id === selectedControlId && (!plan || item.planning_node_id === plan.node_id)) ?? controls.find(item => item.planning_node_id === plan?.node_id);
  const selectControl = nodeId => { const control = controls.find(item => item.node_id === nodeId); if (control) { setSelectedControlId(control.node_id); setSelectedPlanId(control.planning_node_id); } };
  const selectPlan = nodeId => { setSelectedPlanId(nodeId); setSelectedControlId(controls.find(item => item.planning_node_id === nodeId)?.node_id ?? ""); };
  const obstacles = useMemo(() => {
    const perceived = business?.perception?.obstacles ?? [], predicted = business?.prediction?.obstacles ?? [];
    const ids = new Set(perceived.map(item => String(item.id)));
    const predictionById = new Map(predicted.map(item => [String(item.id), item]));
    return [...perceived.map(item => ({ ...item, priority: item.priority ?? predictionById.get(String(item.id))?.priority })), ...predicted.filter(item => !ids.has(String(item.id)))];
  }, [business]);
  const obstacleIds = [...new Set([...obstacles.map(item => String(item.id)), ...(business?.prediction?.trajectories ?? []).map(item => String(item.id)), ...(plan?.obstacle_decisions ?? []).map(item => String(item.id))])];
  const summary = plan?.summary ?? {};
  const summaries = [["主决策", decisionText(plan?.decision?.types)], ["轨迹点", summary.point_count ?? (plan?.record_matched === true && Array.isArray(plan?.points) ? plan.points.length : "不可用")], ["时域", fmt(summary.horizon_s, "s")], ["路径长度", fmt(summary.path_length_m, "m")], ["重规划", summary.is_replan === true ? "是" : summary.is_replan === false ? "否" : "不可用"], ["轨迹类型", summary.trajectory_type ?? "不可用"]];
  const matchedControls = controls.filter(item => item.record_matched === true).length;
  return <section className="record-business-panel" aria-label="record 场景与 Control 业务数据">
    <DataComponent id="runtime-record-scene" queryId={QUERY} queryIds={[QUERY, "runtime_lane_map"]} kind="custom" title="场景、预测与规划轨迹" variant="card" sourceRowsByQuery={{[QUERY]:sourceRows,runtime_lane_map:lanes}} displayRows={[...(plan ? [plan] : []), ...lanes]}
      description="仅叠加已核实的公共 map 世界坐标。图上原点取规划参考点作平移，XY 使用相同比例；Control 目标点是横向控制目标，并非实际车位。"
      headerControls={<div className="rb-scene-controls">{plans.length ? <Dropdown label="Planning 轨迹" showLabel value={plan?.node_id ?? ""} choices={plans.map(item => item.node_id)} choiceLabels={Object.fromEntries(plans.map(item => [item.node_id, `Planning ${item.sequence ?? "—"}`]))} onChange={selectPlan} /> : <span className="rb-missing">没有关联 Planning record</span>}{obstacleIds.length > 0 && <Dropdown label="障碍物" showLabel value={obstacleIds.includes(selectedObstacle) ? selectedObstacle : "all"} choices={["all", ...obstacleIds]} choiceLabels={{ all: "全部障碍物" }} onChange={setSelectedObstacle} />}<Dropdown label="视窗" showLabel value={viewport === "selected" && selectedObstacle === "all" ? "all" : viewport} choices={["all", "near", ...(selectedObstacle !== "all" ? ["selected"] : [])]} choiceLabels={{ all: "全部已关联对象", near: "近场（等比例）", selected: "所选对象与规划" }} onChange={setViewport} /></div>}
    >
      <div className="rb-business-summary" data-reviewed-rows>{summaries.map(([label, value]) => <div key={label}><span>{label}</span><strong>{value}</strong></div>)}</div>
      <div className="rb-scene-options"><label><input type="checkbox" checked={showObstacles} onChange={event => setShowObstacles(event.target.checked)} />障碍物</label><label><input type="checkbox" checked={showPredictions} onChange={event => setShowPredictions(event.target.checked)} />Prediction 轨迹</label><MatchedMessages message={business?.perception} label="Perception" /><MatchedMessages message={business?.prediction} label="Prediction" /></div>
      <div className="rb-lane-options" data-reviewed-rows><label><input type="checkbox" checked={showLanes} onChange={event=>setShowLanes(event.target.checked)} disabled={!lanes.length} />地图车道</label><label><input type="checkbox" checked={showLaneIds} onChange={event=>setShowLaneIds(event.target.checked)} disabled={!showLanes || !lanes.length} />车道ID</label><span>{lanes.length ? "高精地图 · 原始中心线与左右边界" : "当前run尚无已提取的地图车道几何"}</span></div>
      <div className="rb-coordinate-note">仅绘制打点与 Record 精确匹配且坐标可用的数据；某个图层为空或缺失时，其他可用图层仍可显示。</div>
      <ScenePlot business={business} plan={plan} control={selectedControl} obstacles={obstacles} selectedObstacle={obstacleIds.includes(selectedObstacle) ? selectedObstacle : "all"} onSelectObstacle={setSelectedObstacle} viewport={viewport} showObstacles={showObstacles} showPredictions={showPredictions} lanes={lanes} showLanes={showLanes} showLaneIds={showLaneIds} />
      <div className="rb-lane-summary" data-reviewed-rows><span>当前参考线车道段：{plan?.summary?.reference_lane_ids?.join("、") || "不可用"}</span><span>目标参考线车道段：{plan?.summary?.target_lane_ids?.join("、") || "不可用"}</span></div>
      {summary.is_replan === true && <p className="rb-replan-reason">重规划原因：{summary.replan_reason || "消息未提供"}</p>}
      <details className="rb-record-table"><summary>障碍物与规划决策（{obstacleIds.length} 个 ID）</summary><div className="rb-table-scroll"><table><thead><tr><th>障碍物</th><th>类型 / 优先级</th><th>世界 XY (m)</th><th>速度 XY (m/s)</th><th>规划决策</th></tr></thead><tbody>{obstacleIds.map(id => { const obstacle = obstacles.find(item => String(item.id) === id), decision = plan?.obstacle_decisions?.find(item => String(item.id) === id); return <tr key={id} className={selectedObstacle === id ? "is-selected" : ""}><td><button type="button" onClick={() => setSelectedObstacle(id)} aria-pressed={selectedObstacle === id}>{id}</button></td><td>{obstacle?.type ?? "不可用"} / {obstacle?.priority ?? "不可用"}</td><td>{fmt(obstacle?.x)}, {fmt(obstacle?.y)}</td><td>{fmt(obstacle?.vx)}, {fmt(obstacle?.vy)}</td><td>{decisionText(decision?.types)}{decision?.details != null && <details><summary>决策细节</summary><pre>{JSON.stringify(decision.details, null, 2)}</pre></details>}</td></tr>; })}</tbody></table>{!obstacleIds.length && <div className="rb-empty">{business?.perception?.matched || business?.prediction?.matched ? "本帧已匹配的消息中没有障碍物。" : "当前 source 没有可关联的障碍物 record。"}</div>}</div></details>
      <details className="rb-record-table"><summary>Planning 决策原文与 record 关联问题</summary><pre>{JSON.stringify({ planning_decision: plan?.decision, status: business?.status, issues: business?.issues ?? [] }, null, 2)}</pre></details>
    </DataComponent>
    <DataComponent id="runtime-record-controls" queryId={QUERY} kind="custom" title="Control 连续执行与轨迹复用" variant="card" sourceRows={sourceRows} displayRows={controls}
      description="曲线覆盖该源帧全部已关联 Control 选择事件；横轴为 LiDAR Source time 后的实际选中时间。record 未匹配与字段缺失保留断点。命令保持 record 的百分比单位。"
      headerControls={controls.length ? <Dropdown label="Control 执行" showLabel value={selectedControl?.node_id ?? ""} choices={controls.map(item => item.node_id)} choiceLabels={Object.fromEntries(controls.map(item => [item.node_id, controlLabel(item)]))} onChange={selectControl} /> : null}
    >
      <div className="rb-control-coverage" data-reviewed-rows><span>本源帧 {controls.length} 次选中轨迹 · record 匹配 {matchedControls} 次 · 未匹配 {controls.length - matchedControls} 次</span><span>点击曲线点的「查看 Control」或下方执行点，可查看本次详情</span></div>
      {controls.length && controls.some(item => item.record_matched === true && [item.current_speed, item.speed_reference, item.speed_error, item.throttle, item.brake, item.steering].some(finite)) ? <ControlCurves controls={controls} selectedControl={selectedControl} onSelect={selectControl} sourceRows={sourceRows} /> : <div className="rb-empty">没有可绘制的已匹配 Control 业务值；已观测选择事件仍保留在下面。</div>}
      <div className="rb-control-selections" role="group" aria-label="选择单次 Control 执行" data-reviewed-rows>{controls.map((control, index) => <button type="button" key={control.node_id} className={`${control.node_id === selectedControl?.node_id ? "is-selected" : ""} ${control.miss === true ? "has-miss" : ""} ${control.record_matched ? "" : "is-unmatched"}`} onClick={() => selectControl(control.node_id)} aria-pressed={control.node_id === selectedControl?.node_id} title={`${controlLabel(control)}；callback ${fmt(control.callback_ms, "ms")}；${control.miss === true ? "Miss" : control.miss === false ? "Meet" : "deadline 未配置 / 不可判定"}`}><i />{control.control_sequence ?? index + 1}</button>)}</div>
      <p className="rb-control-key">橙色为当前选择 · 红色为已判定 Miss · 空心为 record 未匹配。读取次序按每条 Planning 轨迹独立计数。</p>
      <ControlDetail control={selectedControl} />
      <details className="rb-record-table"><summary>Control 全部选中、复用与 callback 账本（{controls.length} 次）</summary><div className="rb-table-scroll"><table><thead><tr><th>Control</th><th>Planning</th><th>本轨迹读取次序</th><th>选中 (ms)</th><th>完整 callback (ms)</th><th>record 匹配</th><th>Deadline</th></tr></thead><tbody>{controls.map(control => <tr key={control.node_id} className={selectedControl?.node_id === control.node_id ? "is-selected" : ""}><td><button type="button" onClick={() => selectControl(control.node_id)}>{control.control_sequence ?? "—"}</button></td><td>{control.planning_sequence ?? "—"}</td><td>{control.use_index ?? "不可用"}</td><td>{fmt(control.selection_ms)}</td><td>{fmt(control.callback_ms)}</td><td>{control.record_matched ? "已匹配" : "未匹配"}</td><td className={control.miss === true ? "rb-miss-text" : ""}>{control.miss === true ? "Miss" : control.miss === false ? "Meet" : "不可判定"}</td></tr>)}</tbody></table></div></details>
    </DataComponent>
  </section>;
}
