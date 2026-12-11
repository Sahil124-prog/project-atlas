/**
 * ATLAS-6R mission controller.
 * Routing: A* over a cylindrical grid of tool-down waypoints around the base.
 * Each edge is tested with the simulator's swept checkCollision (which includes
 * the carried box), so no obstacle coordinates are hardcoded.
 */
const HOVER = 0.14;      // vertical approach / retreat distance (m)
const MARGIN = 0.012;    // extra clearance requested while in transit (m)
const GRASP_TRIES = 4;
const SAMPLES = 25;      // pose readings averaged to reduce sensor noise

const RADII = [0.34, 0.46, 0.58, 0.68];
const HEIGHTS = [0.24, 0.38, 0.52, 0.66, 0.80];
const ANGLES = Array.from({ length: 21 }, (_, i) => -2.0 + i * 0.2);

function must(result, step) {
  if (!result.ok) throw new Error(`${step}: ${result.code} ${result.message}`);
  return result.data;
}

const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
const up = (p, dz) => [p[0], p[1], p[2] + dz];

function readObject(tools, id) {
  const sum = [0, 0, 0];
  let sin = 0;
  let cos = 0;
  for (let i = 0; i < SAMPLES; i++) {
    const pose = must(tools.getObjectPose(id), 'getObjectPose');
    pose.position.forEach((v, k) => { sum[k] += v / SAMPLES; });
    sin += Math.sin(pose.yaw);
    cos += Math.cos(pose.yaw);
  }
  return { position: sum, yaw: Math.atan2(sin, cos) };
}

/** Joint solution for a pose whose segment from `fromJoints` is collision-free, else null. */
function reachable(tools, fromJoints, position, yaw) {
  const ik = tools.solveIK({ position, yaw }, { seedJoints: fromJoints });
  if (!ik.ok) return null;
  const toJoints = ik.data.joints;
  const check = tools.checkCollision({ fromJoints, toJoints }, { safetyMargin: MARGIN });
  return check.ok && !check.data.colliding ? toJoints : null;
}

/** A* from the current joints to `goal`. Returns a list of joint targets. */
function planPath(tools, goal, yaw) {
  const startJoints = must(tools.getJointPositions(), 'getJointPositions');
  const start = must(tools.getEndEffectorPose(), 'getEndEffectorPose').position;

  const grid = [];
  for (const r of RADII) {
    for (const a of ANGLES) {
      for (const z of HEIGHTS) grid.push([r * Math.cos(a), r * Math.sin(a), z]);
    }
  }

  const open = [{ pos: start, joints: startJoints, cost: 0, score: dist(start, goal), parent: null }];
  const closed = new Set();

  while (open.length) {
    open.sort((a, b) => b.score - a.score);
    const node = open.pop();
    if (node.id !== undefined) {
      if (closed.has(node.id)) continue;
      closed.add(node.id);
    }

    const finish = reachable(tools, node.joints, goal, yaw);
    if (finish) {
      const path = [finish];
      for (let n = node; n.parent; n = n.parent) path.unshift(n.joints);
      return path;
    }

    grid.forEach((pos, id) => {
      const step = dist(node.pos, pos);
      // The first hop may be longer so the arm can join the grid from anywhere.
      if (closed.has(id) || step > (node.parent ? 0.22 : 0.35)) return;
      const joints = reachable(tools, node.joints, pos, yaw);
      if (!joints) return;
      const cost = node.cost + step + 0.02; // small penalty per waypoint
      open.push({ id, pos, joints, cost, score: cost + dist(pos, goal), parent: node });
    });
  }
  throw new Error(`No collision-free path to ${goal.map((v) => v.toFixed(2))}`);
}

function travel(tools, goal, yaw) {
  for (const joints of planPath(tools, goal, yaw)) {
    // Same joint-space motion that was collision-checked.
    must(tools.moveJoints(joints, { speedScale: 0.8 }), 'moveJoints');
  }
}

function straight(tools, position, yaw) {
  must(tools.moveToPose({ position, yaw }, { mode: 'linear', speedScale: 0.4 }), 'linear move');
}

function pick(tools, id) {
  for (let attempt = 1; attempt <= GRASP_TRIES; attempt++) {
    const { position, yaw } = readObject(tools, id);
    travel(tools, up(position, HOVER), yaw);
    straight(tools, position, yaw);

    const grip = tools.closeGripper();
    if (grip.ok && must(tools.inspectGripper(), 'inspectGripper').holdingObjectId === id) {
      straight(tools, up(position, HOVER), yaw);
      return { yaw, attempt };
    }
    if (!grip.ok && !['GRIPPER_SLIP_FAULT', 'OBJECT_NOT_IN_RANGE'].includes(grip.code)) {
      must(grip, 'closeGripper');
    }
    must(tools.openGripper(), 'openGripper');
    straight(tools, up(position, HOVER), yaw);
  }
  throw new Error(`Could not grasp ${id} after ${GRASP_TRIES} attempts`);
}

export async function runMission(tools, context = {}) {
  const env = must(tools.scanEnvironment(), 'scanEnvironment');
  const target = env.destination;
  const { yaw, attempt } = pick(tools, target.targetObjectId);

  const place = up(target.position, 0.004);
  travel(tools, up(place, HOVER), yaw);
  straight(tools, place, yaw);
  must(tools.openGripper(), 'openGripper');
  straight(tools, up(place, HOVER), yaw);

  return {
    controller: 'astar-waypoint-planner',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    graspAttempts: attempt,
    missionStatus: must(tools.getMissionStatus(), 'getMissionStatus'),
  };
}

export default runMission;

