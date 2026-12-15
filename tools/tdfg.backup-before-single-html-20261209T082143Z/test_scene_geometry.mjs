import assert from "node:assert/strict";
import { sceneLayers } from "./dashboard_content/dashboard/sceneGeometry.mjs";

const points = [{ x: 10, y: 20, t: 0 }, { x: 30, y: 20, t: 1 }];
const plan = { record_matched: true, points_available: true, spatial_usable: true, points };
const business = { coordinate_frame: "map", spatial_alignment_verified: true,
  perception: { matched: true, obstacles: [], obstacle_count: 0 },
  prediction: { matched: true, trajectories: [], obstacle_count: 0 }, planning: [plan], controls: [] };
const before = JSON.stringify({ business, plan });

// Zero obstacles or forecasts must not close a valid Planning layer.
let layers = sceneLayers(business, plan, undefined, []);
assert.deepEqual(layers.planningPoints, points);
assert.deepEqual(layers.trajectories, []);
assert.deepEqual(layers.obstacles, []);
assert.equal(layers.hasMatchedRecord, true);
assert.equal(layers.verified, true);
assert.equal(JSON.stringify({ business, plan }), before);

// Sparse valid forecasts remain visible, while rejected far-away geometry is
// removed before the renderer chooses its origin and computes its extent.
const forecast = { id: "1", spatial_usable: true, points: [{ x: 15, y: 20 }] };
const rejectedForecast = { id: "2", spatial_usable: false, points: [{ x: 900000, y: 900000 }] };
const obstacle = { id: "1", spatial_usable: true, x: 15, y: 20 };
const rejectedObstacle = { id: "2", spatial_usable: false, x: -900000, y: -900000 };
layers = sceneLayers({ ...business, prediction: { matched: true, trajectories: [forecast, rejectedForecast] } }, plan, null, [obstacle, rejectedObstacle]);
assert.deepEqual(layers.trajectories, [forecast]);
assert.deepEqual(layers.obstacles, [obstacle]);
const fitted = [...layers.planningPoints, ...layers.obstacles, ...layers.trajectories.flatMap(item => item.points)];
assert.equal(Math.min(...fitted.map(item => item.x)), 10);
assert.equal(Math.max(...fitted.map(item => item.x)), 30);

// Explicit record mismatch wins over a usable flag; raw data is not altered.
const control = { record_matched: true, spatial_usable: true, debug_values_valid: true,
  trajectory_identity_verified: true, ego_x: 10, ego_y: 20, target_x: 11, target_y: 21 };
layers = sceneLayers(business, { ...plan, record_matched: false }, { ...control, record_matched: false }, []);
assert.deepEqual(layers.planningPoints, []);
assert.equal(layers.ego, null);
assert.equal(layers.target, null);
assert.deepEqual(sceneLayers(business, { ...plan, points_available: false }, null, []).planningPoints, []);
assert.deepEqual(sceneLayers(business, { ...plan, spatial_usable: false }, null, []).planningPoints, []);
assert.deepEqual(sceneLayers({ ...business, prediction: { matched: false, trajectories: [forecast] } }, plan, null, []).trajectories, []);

// Control feedback and its target retain their existing debug/identity rules.
assert.deepEqual(sceneLayers(business, plan, control).target, { x: 11, y: 21 });
layers = sceneLayers(business, plan, { ...control, trajectory_identity_verified: false });
assert.deepEqual(layers.ego, { x: 10, y: 20 });
assert.equal(layers.target, null);
assert.equal(sceneLayers(business, plan, { ...control, debug_values_valid: false }).ego, null);
assert.equal(sceneLayers(business, plan, { ...control, spatial_usable: false }).target, null);

// Old payloads use their verified global contract; new layer flags cannot
// move non-map coordinates onto the common map plot.
const { spatial_usable, ...legacyPlan } = plan;
const legacyForecast = { id: "legacy", points: [{ x: 12, y: 21 }] };
layers = sceneLayers({ ...business, prediction: { matched: true, trajectories: [legacyForecast] } }, legacyPlan, null, [{ id: "legacy", x: 12, y: 21 }]);
assert.deepEqual(layers.planningPoints, points);
assert.deepEqual(layers.trajectories, [legacyForecast]);
assert.equal(layers.obstacles.length, 1);
layers = sceneLayers({ ...business, spatial_alignment_verified: false }, legacyPlan, null, []);
assert.deepEqual(layers.planningPoints, []);
layers = sceneLayers({ ...business, coordinate_frame: "vehicle" }, plan, control, [obstacle]);
assert.deepEqual(layers.planningPoints, []);
assert.deepEqual(layers.obstacles, []);
assert.equal(layers.target, null);
assert.equal(sceneLayers({ coordinate_frame: "map", spatial_alignment_verified: false }, null, null).hasMatchedRecord, false);
console.log("scene geometry checks passed: sparse/empty layers, per-item gating, exact-match requirements, viewport eligibility, control identity and legacy payloads");
