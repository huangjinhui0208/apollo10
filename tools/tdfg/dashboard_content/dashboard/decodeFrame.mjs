// Keep raw nanosecond strings exact. Only the selected frame is expanded for UI.
export function decodeFrame(frame, codec) {
  if (!frame || !codec || !["node-columnar-v1", "node-sparse-v2"].includes(codec.version) || !Array.isArray(frame.nodes?.[0])) return frame;
  const columns = codec.node_columns ?? [];
  const stringFields = new Set(codec.node_string_fields ?? []);
  const decodeString = index => {
    const value = codec.node_strings[index];
    return Array.isArray(value) ? codec.node_string_prefixes[value[0]] + value[1] : value;
  };
  const nodes = frame.nodes.map(encoded => {
    const cells = codec.version === "node-sparse-v2" ? [...codec.node_default_cells] : encoded;
    if (codec.version === "node-sparse-v2") {
      for (let index = 0; index < encoded.length; index += 2) cells[encoded[index]] = encoded[index + 1];
    }
    const node = {};
    cells.forEach((cell, index) => {
      if (cell === codec.missing_cell || index >= columns.length) return;
      const key = columns[index];
      node[key] = cell !== null && stringFields.has(key) && Number.isInteger(cell) ? decodeString(cell) : cell;
    });
    return node;
  });
  nodes.forEach((node, index) => { if (node.id === codec.derived_cell) node.id = `n${index}`; });
  const localNodes = new Map(nodes.map(node => [node.id, node]));
  const resolve = (node, key) => {
    if (node[key] !== codec.derived_cell) return node[key];
    const rule = codec.node_derived_fields[key];
    let value;
    if (Array.isArray(rule)) {
      const [end, start] = rule.map(endpoint => endpoint.startsWith("$") ? frame[endpoint.slice(1)] : resolve(node, endpoint));
      value = end === null || end === undefined || start === null || start === undefined ? null : Number(BigInt(end) - BigInt(start)) / 1e6;
    } else if (rule.kind === "original_event_id") {
      const prefix = node.frame_instance_id != null ? "w:" : node.stage ? "s:" : "j:";
      value = prefix + (resolve(node, "event_id_begin") || resolve(node, "event_id_end"));
    } else if (rule.kind === "copy") {
      value = resolve(node, rule.field);
    } else if (rule.kind === "parent") {
      value = resolve(localNodes.get(node.parent_id), rule.field);
    } else {
      throw new Error(`Unsupported node codec rule: ${key}`);
    }
    node[key] = value;
    return value;
  };
  nodes.forEach(node => Object.keys(node).forEach(key => { if (node[key] === codec.derived_cell) resolve(node, key); }));
  return { ...frame, nodes };
}
