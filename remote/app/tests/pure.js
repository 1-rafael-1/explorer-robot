import {
  CODE_ALPHABET,
  PROTOCOL,
  labelForActivity,
  normalise180,
  normalise360,
  needsRotate,
  centidegrees,
  formatCode,
  isCompleteCode,
  invalidCodeCharacters,
  codeHint,
  normaliseCode,
} from '../js/protocol.js';
import {
  FOOTPRINT,
  NEAR_RETURN_CM,
  OCCLUSION_EDGE_MIN_CM,
  OCCLUSION_EDGE_RATIO,
  bearingDeg,
  buildScan,
  distanceCm,
  fitScale,
  planLeg,
  pointInFootprint,
  relativeBearingDeg,
  screenToWorld,
  slotAngleDeg,
  worldToScreen,
} from '../js/geometry.js';
import { apply, createStore, initialState, latestPose, powerView, unreadEvents } from '../js/store.js';
import { assert, assertClose, assertEqual, autorun, test } from './harness.js';

const RAD = Math.PI / 180;
const ORIGIN = { x: 0, y: 0, yaw: 0 };

/** Builds a one-degree scan value in integer millimetres with the v1 conventions. */
function scanValue(ranges) {
  return { ranges_mm: ranges, first_deg: 0, step_deg: 1, clockwise: true };
}

test('the App Boundary protocol version is 2', () => {
  assertEqual(PROTOCOL, 2);
});

test('the pairing code is normalised and validated against the panel alphabet', () => {
  assertEqual(normaliseCode('abcd-efgh jkmn'), 'ABCDEFGHJKMN');
  assertEqual(formatCode('abcdefghjkmn'), 'ABCD-EFGH-JKMN');
  assert(isCompleteCode('ABCD EFGH JKMN'));
  assert(!isCompleteCode('ABCD EFGH JKM'));
  assert(!isCompleteCode('ABCD EFGH JKMI'));
  assert(invalidCodeCharacters('ABCDILOU').includes('I'));
  assert(invalidCodeCharacters('ABCDILOU').includes('L'));
  assert(invalidCodeCharacters('ABCDILOU').includes('O'));
  assert(invalidCodeCharacters('ABCDILOU').includes('U'));
  assertEqual(invalidCodeCharacters(CODE_ALPHABET), []);
  assert(/I, L, O and U/.test(codeHint('ABCDILOU')));
});

test('Activity labels are local only for Idle, Booting and Manual Drive', () => {
  assertEqual(labelForActivity(0), 'Idle');
  assertEqual(labelForActivity(1), 'Booting');
  assertEqual(labelForActivity(0x000d), 'Manual Drive');
  assertEqual(labelForActivity(5, [{ id: 5, label: 'Coast and Avoid' }]), 'Coast and Avoid');
  assertEqual(labelForActivity(99, []), 'Activity 0x0063');
});

test('angles normalise and the rotate skip is a zero centidegree', () => {
  assertEqual(normalise180(190), -170);
  assertEqual(normalise360(-10), 350);
  assert(!needsRotate(0.004));
  assert(needsRotate(0.006));
  assertEqual(centidegrees(12.345), 1235);
});

test('bearing and distance follow the world frame', () => {
  const pose = { x: 0, y: 0, yaw: 0 };
  assertClose(distanceCm(pose, { x: 100, y: 0 }), 100, 1e-9);
  assertClose(bearingDeg(pose, { x: 100, y: 0 }), 0, 1e-9);
  assertClose(bearingDeg(pose, { x: 0, y: 100 }), 90, 1e-9);
  assertClose(relativeBearingDeg({ x: 0, y: 0, yaw: 90 }, { x: 0, y: 100 }), 0, 1e-9);
  assertClose(relativeBearingDeg({ x: 0, y: 0, yaw: 90 }, { x: 100, y: 0 }), -90, 1e-9);
});

test('the two-leg plan carries the target, bearing and centidegree turn', () => {
  const leg = planLeg({ x: 0, y: 0, yaw: 0 }, { x: 0, y: 100 });
  assertEqual(leg.target, { x: 0, y: 100 });
  assertClose(leg.distance_cm, 100, 1e-9);
  assertClose(leg.bearing_deg, 90, 1e-9);
  assertClose(leg.angle_deg, 90, 1e-9);
  assertEqual(leg.rotate_centideg, 9000);
  assert(leg.needs_rotate);
});

test('LiDAR slot 0 is ahead and the slots run clockwise', () => {
  assertClose(slotAngleDeg({ x: 0, y: 0, yaw: 0 }, 0, 1, true, 90), -90, 1e-9);
  assertClose(slotAngleDeg({ x: 0, y: 0, yaw: 0 }, 0, 1, false, 90), 90, 1e-9);
  assertClose(slotAngleDeg({ x: 0, y: 0, yaw: 90 }, 0, 1, true, 0), 90, 1e-9);
  // `first_deg` and `step_deg` are honoured, not assumed to be 0 and 1.
  assertClose(slotAngleDeg({ x: 0, y: 0, yaw: 0 }, 10, 2, true, 5), -20, 1e-9);
  const points = buildScan({ x: 0, y: 0, yaw: 0 }, { ranges_mm: [1000, null, 2000], first_deg: 0, step_deg: 1, clockwise: true }).points;
  assertEqual(points.length, 2);
  assertClose(points[0].x, 100, 1e-9);
  assertClose(points[0].y, 0, 1e-9);
  assertClose(points[1].x, 200 * Math.cos(-2 * (Math.PI / 180)), 1e-9);
});

test('the camera transform round-trips a world point', () => {
  const view = { width: 800, height: 600, scale: 2, centerX: 50, centerY: -20, cx: 400, cy: 300 };
  const screen = worldToScreen(view, { x: 120, y: 30 });
  const world = screenToWorld(view, screen.x, screen.y);
  assertClose(world.x, 120, 1e-9);
  assertClose(world.y, 30, 1e-9);
  assert(fitScale(800, 600) > 0);
});

test('the tap guard is the drawn robot footprint', () => {
  const pose = { x: 0, y: 0, yaw: 0 };
  assert(pointInFootprint(pose, { x: 5, y: 0 }, 1));
  assert(!pointInFootprint(pose, { x: 5 + FOOTPRINT.halfLengthCm * 4, y: 0 }, 1));
  assert(pointInFootprint({ x: 0, y: 0, yaw: 90 }, { x: 0, y: 5 }, 1));
  assert(!pointInFootprint({ x: 0, y: 0, yaw: 90 }, { x: 30, y: 0 }, 1));
});

test('the store merges a snapshot, dedupes streams and keeps unknown as null', () => {
  let state = initialState();
  state = apply(state, { type: 'hello', protocol: 2, server: { name: 'explorer-remote' }, robot: { model: null } });
  state = apply(state, {
    type: 'snapshot',
    protocol: 2,
    boot_id: 42,
    ts: 1000,
    streams: [
      { name: 'power', seq: 1, ts: 1000, v: { level: null, voltage_mv: 12000 } },
      { name: 'motion', seq: 1, ts: 1000, v: { left: 10, right: -10 } },
    ],
    last_terminal: null,
    events: [],
    event_cursor: 0,
    catalogue: { procedures: [{ id: 5, label: 'Coast and Avoid' }] },
    bridge: null,
  });
  assertEqual(state.bootId, 42);
  assertEqual(state.streams.power.v.level, null);
  assertEqual(state.streams.motion.v.left, 10);
  assertEqual(state.catalogue[0].label, 'Coast and Avoid');
  assertEqual(latestPose(state), { x: 0, y: 0, yaw: 0, ts: 0, identity: true });
  assertEqual(powerView(state), { level: null, voltage_mv: 12000, ts: 1000 });

  const after = apply(state, { type: 'stream', name: 'power', seq: 1, ts: 2000, v: { level: 50, voltage_mv: 12000 } });
  assertEqual(after, state, 'an older or equal stream sequence must be ignored');
});

test('Events dedupe by boot id and sequence; overflow is a notice', () => {
  let state = { ...initialState(), bootId: 7 };
  const event = { type: 'event', boot_id: 7, seq: 3, ts: 10, name: 'obstacle', v: { detected: true, source: 'lidar' } };
  state = apply(state, event);
  state = apply(state, event);
  assertEqual(state.events.length, 1);
  state = apply(state, { type: 'event', boot_id: 7, seq: 5, ts: 20, name: 'event_overflow', v: { dropped: 2 } });
  assertEqual(state.overflowAt, 20);
  assert(state.eventGap, 'a skipped sequence marks a gap');
});

test('a Boot Id change clears robot state; a same-Boot-Id snapshot keeps the plan', () => {
  const plan = { target: { x: 100, y: 0 }, distance_cm: 100, angle_deg: 0, pose: { x: 0, y: 0, yaw: 0 } };
  let state = {
    ...initialState(),
    bootId: 1,
    streams: { activity: { name: 'activity', seq: 1, ts: 1, v: { id: 0, stage: 'running', percent: null, detail: '' } } },
    drive: { plan, stage: 'idle', report: null, sequence: null },
  };
  state = apply(state, {
    type: 'snapshot',
    protocol: 2,
    boot_id: 1,
    ts: 2,
    streams: [],
    last_terminal: null,
    events: [],
    event_cursor: 0,
    catalogue: null,
    bridge: null,
  });
  assertEqual(state.drive.plan, plan, 'a same-Boot-Id snapshot preserves the plan');

  state = apply(state, {
    type: 'snapshot',
    protocol: 2,
    boot_id: 2,
    ts: 3,
    streams: [],
    last_terminal: null,
    events: [],
    event_cursor: 0,
    catalogue: null,
    bridge: null,
  });
  assertEqual(state.bootId, 2);
  assertEqual(state.streams, {});
  assertEqual(state.drive.plan, null);
  assertEqual(state.drive.report.kind, 'unknown');
});

test('a terminal Activity becomes the Result Report and an operator stop is a Stopped card', () => {
  let state = { ...initialState(), bootId: 1 };
  state = apply(state, { type: 'stream', name: 'activity', seq: 1, ts: 10, v: { id: 5, stage: 'running', percent: 20, detail: '' } });
  state = apply(state, { type: 'stream', name: 'activity', seq: 2, ts: 20, v: { id: 5, stage: 'complete', percent: 100, detail: 'done' } });
  assertEqual(state.lastTerminal.v.stage, 'complete');

  state = { ...initialState(), bootId: 1 };
  state = apply(state, { type: 'stream', name: 'activity', seq: 1, ts: 10, v: { id: 5, stage: 'running', percent: 20, detail: '' } });
  state = apply(state, { type: 'stream', name: 'activity', seq: 2, ts: 20, v: { id: 0, stage: 'running', percent: null, detail: '' } });
  assert(state.activityStopped, 'leaving running without a terminal event is a Stopped card');
});

test('the unread count follows the replay cursor', () => {
  let state = { ...initialState(), bootId: 1, eventCursor: 2, seenEventSeq: 2 };
  state = apply(state, { type: 'event', boot_id: 1, seq: 3, ts: 10, name: 'obstacle', v: { detected: true, source: 'lidar' } });
  assertEqual(unreadEvents(state), 1);
  state = apply(state, { type: '@seen' });
  assertEqual(unreadEvents(state), 0);
});

test('the store notifies subscribers and ignores unknown messages', () => {
  const store = createStore();
  let calls = 0;
  const off = store.subscribe(() => {
    calls += 1;
  });
  store.dispatch({ type: 'mystery' });
  assertEqual(calls, 0, 'an unknown message leaves the state alone');
  store.dispatch({ type: '@link', link: 'open' });
  assertEqual(calls, 1);
  assertEqual(store.state.link, 'open');
  off();
});

test('a full scan closes the Seen Polygon through the returns', () => {
  const ranges = Array.from({ length: 360 }, () => 3000);
  const { points, seen, edges, notches } = buildScan(ORIGIN, scanValue(ranges));

  assertEqual(edges.length, 0, 'a flat wall has no significant range step');
  assertEqual(notches.length, 0, 'a flat wall has no No Return notch');
  assertEqual(points.length, 360, 'every slot projects one return');
  assertEqual(seen.length, 360, 'the ring closes return-to-return');
  assertEqual(seen.filter((point) => point.slot == null).length, 0, 'no false pose notch at the seam');
  assertEqual(seen[0].slot, 0);
  assertClose(seen[0].x, 300, 1e-9);
  assertClose(seen[0].y, 0, 1e-9);
  assertEqual(seen[359].slot, 359);
});

test('a No Return notches the Seen Polygon back to the pose', () => {
  const ranges = Array.from({ length: 360 }, () => 3000);
  ranges[10] = null;
  const { seen, edges, notches } = buildScan(ORIGIN, scanValue(ranges));

  assertEqual(edges.length, 0);
  // One notch vertex at the pose; the returns still close the rest of the ring.
  assertEqual(seen.filter((point) => point.slot == null).length, 1);
  assertEqual(seen.length, 360, '359 returns plus the single pose notch vertex');
  assertEqual(notches.length, 1);
  assertEqual(notches[0].before.slot, 9);
  assertEqual(notches[0].after.slot, 11);

  const seam = Array.from({ length: 360 }, () => 3000);
  seam[0] = null;
  const seamScan = buildScan(ORIGIN, scanValue(seam));
  assertEqual(seamScan.notches.length, 1, 'a No Return at slot 0 is still one notch');
  assertEqual(seamScan.notches[0].before.slot, 359);
  assertEqual(seamScan.notches[0].after.slot, 1);
  assertEqual(seamScan.seen[0].slot, 1, 'the ring starts after the seam notch');
  assertEqual(
    seamScan.seen[seamScan.seen.length - 1],
    { x: 0, y: 0 },
    'and closes through the pose',
  );
});

test('a significant range step becomes an Occlusion Edge', () => {
  const ranges = Array.from({ length: 360 }, () => 3000);
  for (let slot = 170; slot <= 190; slot += 1) ranges[slot] = 600;

  const { edges } = buildScan(ORIGIN, scanValue(ranges));
  const at = (seam) => edges.find((edge) => edge.seamSlot === seam);
  assert(at(169), 'the fall into the object is an Occlusion Edge');
  assert(at(190), 'the rise out of the object is an Occlusion Edge');
  assertEqual(at(169).nearPoint.range, 60);
  assertEqual(at(169).farPoint.range, 300);
  assertEqual(at(190).nearPoint.range, 60);
  assertEqual(at(190).farPoint.range, 300);
});

test('the Occlusion Edge threshold stays in centimetres for millimetre inputs', () => {
  // A step is an edge only when it is at least the greater of the absolute
  // floor and the relative fraction of the nearer return. The input is
  // millimetres; the geometry converts to centimetres before comparing.
  const floorMm = OCCLUSION_EDGE_MIN_CM * 10;
  const ratio = OCCLUSION_EDGE_RATIO;

  // The step is measured against the nearer return, so a step `s` off a base
  // `b` is relative when `s >= ratio * (b - s)`; solve for the crossover.
  const base = 5000;
  const crossover = (ratio * base) / (1 + ratio);
  const ranges = Array.from({ length: 360 }, () => base);
  ranges[10] = base - (Math.floor(crossover) - 1); // just under the relative threshold
  ranges[20] = base - (Math.ceil(crossover) + 1); // just over it
  const seams = new Set(
    buildScan(ORIGIN, scanValue(ranges)).edges.map((edge) => edge.seamSlot),
  );
  assert(!seams.has(10), 'a step just under the relative threshold is not an edge');
  assert(seams.has(20), 'a step just over the relative threshold is an edge');

  // A near base keeps the absolute floor above the relative share.
  const near = 100;
  const nearRanges = Array.from({ length: 360 }, () => near);
  nearRanges[10] = near + floorMm - 1; // just under the 20 cm floor
  nearRanges[20] = near + floorMm + 1; // just over it
  const nearSeams = new Set(
    buildScan(ORIGIN, scanValue(nearRanges)).edges.map((edge) => edge.seamSlot),
  );
  assert(!nearSeams.has(10), 'a step just under the absolute floor is not an edge');
  assert(nearSeams.has(20), 'a step just over the absolute floor is an edge');
});

test('a near run across slot 0 is ordered cyclically', () => {
  const ranges = Array.from({ length: 360 }, () => 3000);
  for (let slot = 355; slot < 360; slot += 1) ranges[slot] = 600;
  for (let slot = 0; slot <= 5; slot += 1) ranges[slot] = 600;

  const { seen, edges } = buildScan(ORIGIN, scanValue(ranges));
  const seams = new Set(edges.map((edge) => edge.seamSlot));
  assert(seams.has(354), 'the fall into the seam-crossing near run');
  assert(seams.has(5), 'the rise out of it');
  assertEqual(
    seen.filter((point) => point.slot != null).length,
    360,
    'the ring keeps every return, including both sides of the seam',
  );
});

test('the Seen Polygon is measured from the pose it is given', () => {
  const ranges = Array.from({ length: 360 }, () => 3000);
  const pose = { x: 100, y: -50, yaw: 20 };
  const { seen } = buildScan(pose, scanValue(ranges));
  assertClose(seen[0].x, pose.x + 300 * Math.cos(pose.yaw * RAD), 1e-9);
  assertClose(seen[0].y, pose.y + 300 * Math.sin(pose.yaw * RAD), 1e-9);
});

test('an empty or all-null scan has no Seen Polygon', () => {
  assertEqual(buildScan(ORIGIN, scanValue([])), { points: [], seen: [], edges: [], notches: [] });

  const nulls = Array.from({ length: 360 }, () => null);
  const { seen, edges, notches } = buildScan(ORIGIN, scanValue(nulls));
  assertEqual(edges.length, 0);
  assertEqual(notches.length, 0, 'there is no return to bound a notch');
  assertEqual(seen.length, 0, 'no measured return means no polygon');
});

test('a null return produces no point, so the cloud draws a gap', () => {
  const pose = { x: 0, y: 0, yaw: 0 };
  const points = buildScan(pose, {
    ranges_mm: [1000, null, 2000, null, 3000],
    first_deg: 0,
    step_deg: 1,
    clockwise: true,
  }).points;
  assertEqual(
    points.map((point) => point.slot),
    [0, 2, 4],
    'only slots with a return survive',
  );
  assertClose(points[0].x, 100, 1e-9);
  assertClose(points[0].y, 0, 1e-9);
  assertClose(points[1].x, 200 * Math.cos(-2 * RAD), 1e-9);
  assertClose(points[1].y, 200 * Math.sin(-2 * RAD), 1e-9);

  const only = buildScan(pose, {
    ranges_mm: [100],
    first_deg: 90,
    step_deg: 5,
    clockwise: false,
  }).points;
  assertClose(only[0].x, 0, 1e-9);
  assertClose(only[0].y, 10, 1e-9);
});

test('a 0 mm return is a valid point at the pose', () => {
  const points = buildScan(ORIGIN, {
    ranges_mm: [0, null, 1000],
    first_deg: 0,
    step_deg: 1,
    clockwise: true,
  }).points;
  assertEqual(points.map((point) => point.slot), [0, 2], '0 mm survives and null is skipped');
  assertEqual(points[0], { slot: 0, range: 0, x: 0, y: 0 });
});

test('buildScan converts millimetres to fractional centimetres without rounding', () => {
  const points = buildScan(ORIGIN, {
    ranges_mm: [1000, 1001],
    first_deg: 0,
    step_deg: 1,
    clockwise: true,
  }).points;
  assertClose(points[0].x, 100, 1e-9);
  assertClose(points[0].range, 100, 1e-9);
  assertClose(points[1].range, 100.1, 1e-9, 'a 1 mm difference survives as 0.1 cm');
  assertClose(points[1].x, 100.1 * Math.cos(-1 * RAD), 1e-9);
  assert(points[1].x !== points[0].x, 'no integer-centimetre rounding collapses the two slots');
});

test('the near-return threshold stays 45 cm against millimetre inputs', () => {
  const points = buildScan(ORIGIN, {
    ranges_mm: [449, 450, 451],
    first_deg: 0,
    step_deg: 1,
    clockwise: true,
  }).points;
  assertClose(points[0].range, 44.9, 1e-9);
  assertClose(points[1].range, 45, 1e-9);
  assertClose(points[2].range, 45.1, 1e-9);
  assert(points[0].range <= NEAR_RETURN_CM, '44.9 cm is near');
  assert(points[1].range <= NEAR_RETURN_CM, '45 cm is the inclusive boundary');
  assert(points[2].range > NEAR_RETURN_CM, '45.1 cm is not near');
});

autorun();
