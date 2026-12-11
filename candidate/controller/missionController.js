/**
 * ATLAS-6R mission controller.
 * Routing: A* over a cylindrical grid of tool-down waypoints around the base.
 * Each edge is tested with the simulator's swept checkCollision (which includes
 * the carried box), so no obstacle coordinates are hardcoded.
 * Edge cost is estimated move time, and redundant waypoints are removed.
 */
const HOVER = 0.12;      // vertical approach / retreat distance (m)
const MARGIN = 0.01;     // extra clearance requested while in transit (m)
const SPEED = 1.0;       // engine maximum (packages/robot-model: maxSpeedScale)
const OVERHEAD = 0.15;   // per-command dispatch/settle time (s)
const MAX_SPEEDS = [2.2, 2.0, 2.4, 3.2, 3.2, 4.0]; // rad/s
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

/** Estimated seconds for one joint-space move: slowest motor plus overhead. */
function moveTime(from, to) {
  return OVERHEAD + Math.max(...to.map((q, i) => Math.abs(q - from[i]) / MAX_SPEEDS[i]));
}

/** A* (cost = estimated move time) from the current joints to `goal`. */
function planPath(tools, goal, yaw) {
  const startJoints = must(tools.getJointPositions(), 'getJointPositions');
  const start = must(tools.getEndEffectorPose(), 'getEndEffectorPose').position;
  const goalIk = tools.solveIK({ position: goal, yaw }, { seedJoints: startJoints });
  const estimate = (joints) => (goalIk.ok ? moveTime(joints, goalIk.data.joints) : 0);

  const grid = [];
  for (const r of RADII) {
    for (const a of ANGLES) {
      for (const z of HEIGHTS) grid.push([r * Math.cos(a), r * Math.sin(a), z]);
    }
  }

  const open = [{ pos: start, joints: startJoints, cost: 0, score: estimate(startJoints), parent: null }];
  const closed = new Set();

  while (open.length) {
    open.sort((a, b) => b.score - a.score);
    const node = open.pop();
    if (node.isGoal) {
      const path = [];
      for (let n = node; n.parent; n = n.parent) path.unshift(n.joints);
      return shortcut(tools, [startJoints, ...path]).slice(1);
    }
    if (node.id !== undefined) {
      if (closed.has(node.id)) continue;
      closed.add(node.id);
    }

    const finish = reachable(tools, node.joints, goal, yaw);
    if (finish) {
      const cost = node.cost + moveTime(node.joints, finish);
      open.push({ isGoal: true, joints: finish, cost, score: cost, parent: node });
    }

    grid.forEach((pos, id) => {
      // The first hop may be longer so the arm can join the grid from anywhere.
      if (closed.has(id) || dist(node.pos, pos) > (node.parent ? 0.3 : 0.4)) return;
      const joints = reachable(tools, node.joints, pos, yaw);
      if (!joints) return;
      const cost = node.cost + moveTime(node.joints, joints);
      open.push({ id, pos, joints, cost, score: cost + estimate(joints), parent: node });
    });
  }
  throw new Error(`No collision-free path to ${goal.map((v) => v.toFixed(2))}`);
}

/** Drop waypoints that can be skipped by a longer collision-free move. */
function shortcut(tools, path) {
  const result = [path[0]];
  let i = 0;
  while (i < path.length - 1) {
    let j = path.length - 1;
    for (; j > i + 1; j--) {
      const check = tools.checkCollision(
        { fromJoints: path[i], toJoints: path[j] },
        { safetyMargin: MARGIN },
      );
      if (check.ok && !check.data.colliding) break;
    }
    result.push(path[j]);
    i = j;
  }
  return result;
}

function travel(tools, goal, yaw) {
  for (const joints of planPath(tools, goal, yaw)) {
    // Same joint-space motion that was collision-checked.
    must(tools.moveJoints(joints, { speedScale: SPEED }), 'moveJoints');
  }
}

function straight(tools, position, yaw) {
  must(tools.moveToPose({ position, yaw }, { mode: 'linear', speedScale: SPEED }), 'linear move');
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
    controller: 'time-cost-astar-planner',
    scenarioId: env.scenarioId,
    seed: context.seed ?? env.seed,
    graspAttempts: attempt,
    missionStatus: must(tools.getMissionStatus(), 'getMissionStatus'),
  };
}

export default runMission;