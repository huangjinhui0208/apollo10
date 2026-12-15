import assert from "node:assert/strict";
import { procFlowNodes, isOverviewNode, timelineRows, timelineEdges } from "./dashboard_content/dashboard/procFlow.mjs";

const root = { id: "p", kind: "module", module: "prediction", tid: "10", callback_start_ns: "1000000000000000000", callback_end_ns: "1000000000000000100" };
const stage = (id, parent_id, module = "prediction", tid = "10", extra = {}) => ({ id, parent_id, kind: "stage", module, tid, start_ns: "1000000000000000010", end_ns: "1000000000000000020", ...extra });
const rows = [root, stage("container", "p"), stage("perception", "p"), stage("writer1", "p"), stage("writer2", "p"),
  stage("evaluator", "perception"), stage("inference", "evaluator"), stage("worker", "p", "prediction", "20"),
  stage("async-tail", "p", "prediction", "10", { end_ns: "1000000000000000101" }),
  stage("before-proc", "p", "prediction", "10", { start_ns: "999999999999999999" }),
  stage("unknown-thread", "p", "prediction", null),
  { id: "l", kind: "module", module: "planning", tid: "30" }, stage("runonce", "l", "planning", "30"), stage("qp", "runonce", "planning", "30"),
  { id: "early-plan", kind: "module", module: "planning", tid: "31" }, stage("early-writer", "early-plan", "planning", "31"),
  { id: "control", kind: "control", module: "control", tid: "40" }, stage("solve", "control", "control", "40"),
  { id: "source", kind: "source", module: "sensor" }];
const before = JSON.stringify(rows);
assert.deepEqual(procFlowNodes(rows).map(node => node.id), ["p", "container", "perception", "writer1", "writer2", "l", "runonce", "early-plan", "early-writer", "control", "solve", "source"]);
assert.equal(JSON.stringify(rows), before);
assert.deepEqual(procFlowNodes([]), []);
console.log("proc flow checks passed: nesting, worker threads, callback bounds, repeated instances, early output, exact ns and immutable evidence");

// Overview rows remain while each group's details and edges collapse independently.
const instance = (id, module, start, end, extra={}) => ({ id, module, kind:"module", start_ms:start, end_ms:end, ...extra });
const detail = (id, parent_id, module, label, start, end) => ({ id, parent_id, module, label, kind:"stage", start_ms:start, end_ms:end, start_ns:String(Math.round(start*1000000)), end_ns:String(Math.round(end*1000000)) });
const frame = { nodes:[
  { id:"sensor", kind:"source", module:"sensor", start_ms:-1, end_ms:-1 },
  { id:"perception-total", kind:"metric", module:"perception.pipeline", start_ms:0, end_ms:2 },
  instance("P1", "perception.preprocess",0,1), instance("fusion", "perception.multi_sensor_fusion",1,2,{publish_ms:1.9}),
  instance("pred", "prediction",3,7,{publish_ns:"6000000",publish_ms:6,output_count:1}),
  detail("container","pred","prediction","container",3.1,4), detail("perception","pred","prediction","perception",4.1,5.9), detail("pred-writer","pred","prediction","writer",6,6.9),
  instance("plan", "planning",8,15,{publish_ns:"10000000",publish_ms:10,output_count:2}),
  detail("runonce","plan","planning","runonce",8.2,9.9), detail("writer-a","plan","planning","writer",10,12), detail("writer-b","plan","planning","writer",13,14),
  instance("control","control",11,11.5,{kind:"control"})
], edges:[{source:"sensor",target:"P1"},{source:"P1",target:"fusion"},{source:"fusion",target:"pred"},{source:"pred",target:"plan"},{source:"plan",target:"control"}],
control_uses:[{id:"control",planning_node_id:"plan",planning_message_id:"output-a"}], planning_outputs:[{id:"output-a",planning_node_id:"plan",publish_ns:"10000000"}] };
const original = JSON.stringify(frame);
const expanded = {perception:true,prediction:true,planning:true};
const expandedRows = timelineRows(frame.nodes, expanded);
assert.deepEqual(expandedRows.map(n=>n.id), ["sensor","perception-total","P1","fusion","pred","container","perception","pred-writer","plan","runonce","writer-a","writer-b","control"]);
const edges = timelineEdges(frame, expandedRows);
const overviewIds = new Set(frame.nodes.filter(isOverviewNode).map(n=>n.id));
assert(edges.every(e=>!overviewIds.has(e.source)&&!overviewIds.has(e.target)));
const publication = edges.find(e=>e.target==="control");
assert.equal(publication.source,"writer-a");
assert.equal(publication.source_ms,10); // Control at 11 precedes Writer return at 12.
assert.equal(edges.find(e=>e.source==="fusion").target,"container");
assert.equal(edges.find(e=>e.source==="fusion").target_ms,3); // Actual input time, not stage start 3.1.
assert.equal(edges.find(e=>e.source==="pred-writer"&&e.target==="runonce").target_ms,8);
assert(edges.some(e=>e.source==="container"&&e.target==="perception"&&e.relation==="OBSERVED_ORDER"&&!e.verified));
for (const module of ["perception","prediction","planning"]) {
  const collapsed = timelineRows(frame.nodes,{...expanded,[module]:false});
  assert(collapsed.some(n=>n.id===(module==="perception"?"perception-total":module==="prediction"?"pred":"plan")));
  const collapsedIds = new Set(collapsed.map(n=>n.id));
  assert(timelineEdges(frame,collapsed).every(e=>collapsedIds.has(e.source)&&collapsedIds.has(e.target)&&!overviewIds.has(e.source)&&!overviewIds.has(e.target)));
}
// Interleaving timestamps never pull another job's children under this overview.
const repeated = [...frame.nodes,instance("pred-2","prediction",3.5,9),detail("container-2","pred-2","prediction","container",3.6,4.5)];
const order = timelineRows(repeated,expanded).map(n=>n.id);
assert.equal(order[order.indexOf("pred-2")+1],"container-2");
assert(order.indexOf("pred-writer")<order.indexOf("pred-2"));
const controlDetail = detail("solve","control","control","solve",11.1,11.4);
const nestedControl = detail("nested-control","solve","control","worker-step",11.2,11.3);
assert(timelineRows([...frame.nodes,controlDetail,nestedControl],{...expanded,control:true}).some(n=>n.id==="nested-control"));
assert(!timelineRows([...frame.nodes,controlDetail,nestedControl],{...expanded,control:false}).some(n=>n.id==="nested-control"));
assert.equal(JSON.stringify(frame),original);
console.log("overview grouping checks passed: all three detail toggles, no overview edges, instance grouping, exact publication/input anchors, temporal-order labels and immutable evidence");
