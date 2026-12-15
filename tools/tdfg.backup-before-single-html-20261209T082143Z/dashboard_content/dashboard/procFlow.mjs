// Scope the diagram to direct stages on the proc thread. Keep full evidence in
// the exported dataset and node inspector; no stage durations are aggregated.
export function procFlowNodes(nodes) {
  const byId = new Map(nodes.map(node => [node.id, node]));
  return nodes.filter(node => {
    if (node.kind !== "stage" || !["prediction", "planning"].includes(node.module)) return true;
    const parent = byId.get(node.parent_id);
    if (parent?.kind !== "module" || parent.module !== node.module) return false;
    if (node.tid == null || parent.tid == null || String(node.tid) !== String(parent.tid)) return false;
    if (node.start_ns != null && parent.callback_start_ns != null && BigInt(node.start_ns) < BigInt(parent.callback_start_ns)) return false;
    if (node.start_ns != null && parent.callback_end_ns != null && BigInt(node.start_ns) > BigInt(parent.callback_end_ns)) return false;
    if (node.end_ns != null && parent.callback_end_ns != null && BigInt(node.end_ns) > BigInt(parent.callback_end_ns)) return false;
    return true;
  });
}

export const isOverviewNode = node => (node.kind === "metric" && node.module === "perception.pipeline") || (node.kind === "module" && ["prediction", "planning"].includes(node.module));

export function isMainFlowNode(node, module) {
  if (module === "perception") return node.kind === "module" && node.module.startsWith("perception.");
  return node.kind === "stage" && node.module === module;
}

const byStart = (a, b) => Number(a.start_ms ?? Infinity) - Number(b.start_ms ?? Infinity);

// Keep each execution instance's overview immediately above its own children.
export function timelineRows(flowNodes, expanded) {
  const rows = flowNodes.filter(node => node.kind === "source").sort(byStart);
  rows.push(...flowNodes.filter(node => node.module === "perception.pipeline" && isOverviewNode(node)).sort(byStart));
  if (expanded.perception) rows.push(...flowNodes.filter(node => isMainFlowNode(node, "perception")).sort(byStart));
  for (const module of ["prediction", "planning"]) {
    for (const parent of flowNodes.filter(node => node.module === module && node.kind !== "stage").sort(byStart)) {
      rows.push(parent);
      if (expanded[module]) rows.push(...flowNodes.filter(node => isMainFlowNode(node, module) && node.parent_id === parent.id).sort(byStart));
    }
  }
  rows.push(...flowNodes.filter(node => node.module === "control" && (node.kind !== "stage" || expanded.control)).sort(byStart));
  return rows;
}

// Project verified message identity onto visible proc stages, never overview bars.
// Writer entry is the publication proxy; writer return may be after Control reads.
export function timelineEdges(frame, rows) {
  const originals = new Map(frame.nodes.map(node => [node.id, node]));
  const visible = new Map(rows.map(node => [node.id, node]));
  const children = parent => rows.filter(node => node.kind === "stage" && node.parent_id === parent.id).sort(byStart);
  const endpoint = (node, side, target) => {
    if (!isOverviewNode(node)) return visible.get(node.id);
    if (node.module === "perception.pipeline") return null;
    const stages = children(node);
    if (side === "in") return stages[0];
    let publication = node.publish_ns;
    if (node.module === "planning" && target.kind === "control") {
      const use = (frame.control_uses ?? []).find(use => use.id === target.id && use.planning_node_id === node.id);
      const output = (frame.planning_outputs ?? []).find(output => output.id === use?.planning_message_id && output.planning_node_id === node.id);
      publication = output?.publish_ns;
    } else if (node.output_count > 1 && String(target.input_sequence) !== String(node.sequence)) {
      return null; // No unique publication endpoint for this transport message.
    }
    const writers = stages.filter(stage => stage.label === "writer" && publication != null && stage.start_ns === publication);
    return writers.length === 1 ? writers[0] : null;
  };
  const edges = [];
  for (const edge of frame.edges ?? []) {
    const a = originals.get(edge.source), b = originals.get(edge.target);
    if (!a || !b) continue;
    const source = endpoint(a, "out", b), target = endpoint(b, "in", a);
    if (!source || !target || isOverviewNode(source) || isOverviewNode(target)) continue;
    const projected = source.id !== a.id || target.id !== b.id;
    edges.push({ ...edge, source: source.id, target: target.id, projected,
      original_source: a.id, original_target: b.id,
      source_ms: source.id !== a.id ? source.start_ms : source.publish_ms ?? source.end_ms,
      target_ms: b.start_ms });
  }
  for (const parent of frame.nodes.filter(isOverviewNode)) {
    if (!["prediction", "planning"].includes(parent.module)) continue;
    const stages = children(parent);
    for (let i = 1; i < stages.length; i++) {
      const a = stages[i-1], b = stages[i];
      if (a.end_ns == null || b.start_ns == null || BigInt(a.end_ns) > BigInt(b.start_ns)) continue;
      edges.push({ source: a.id, target: b.id, source_ms: a.end_ms, target_ms: b.start_ms,
        relation: "OBSERVED_ORDER", verified: false, evidence: "Same proc thread, consecutive observed main-flow stages; temporal order only" });
    }
  }
  return edges;
}
