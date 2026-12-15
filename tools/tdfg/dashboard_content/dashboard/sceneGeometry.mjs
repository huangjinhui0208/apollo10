// Select spatial layers before choosing the plot origin or fitting its viewport.
// Business summaries and raw tables retain all observed values separately.
const finite = value => value !== null && value !== undefined && value !== "" && Number.isFinite(Number(value));

export function sceneLayers(business, plan, control, obstacles = []) {
  const map = business?.coordinate_frame === "map";
  const verified = map && business?.spatial_alignment_verified === true;
  const usable = item => map && item && (item.spatial_usable === undefined ? verified : item.spatial_usable === true);
  const hasMatchedRecord = business?.perception?.matched === true || business?.prediction?.matched === true
    || (business?.planning ?? []).some(item => item.record_matched === true)
    || (business?.controls ?? []).some(item => item.record_matched === true)
    || plan?.record_matched === true || control?.record_matched === true;
  const planningPoints = usable(plan) && plan.record_matched === true && plan.points_available === true ? plan.points ?? [] : [];
  const trajectories = business?.prediction?.matched === true ? (business.prediction.trajectories ?? []).filter(usable) : [];
  const objectsMatched = business?.perception?.matched === true || business?.prediction?.matched === true;
  const spatialObstacles = objectsMatched ? obstacles.filter(item => usable(item) && item.record_matched !== false) : [];
  const validControl = usable(control) && control.record_matched === true && control.debug_values_valid !== false;
  const ego = validControl && finite(control.ego_x) && finite(control.ego_y)
    ? { x: Number(control.ego_x), y: Number(control.ego_y) } : null;
  const target = validControl && control.trajectory_identity_verified !== false && finite(control.target_x) && finite(control.target_y)
    ? { x: Number(control.target_x), y: Number(control.target_y) } : null;
  return { verified, hasMatchedRecord, planningPoints, trajectories, obstacles: spatialObstacles, ego, target };
}
