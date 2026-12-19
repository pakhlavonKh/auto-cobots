// Turn live ROS messages or replay events into one plain "scene" in the fixed frame (#54).
// Pure functions, so the map view and the tests share them.

import { compose } from './tf.js';
import { yawFromQuaternion } from './tf.js';

const strip = (f) => (f || '').replace(/^\/+/, '');

export function liveScene(live, tf, fixedFrame, baseFrame) {
  const robot = tf.lookup(fixedFrame, baseFrame);
  const toFixed = (frame, p) => {
    const f = strip(frame) || fixedFrame;
    return tf.transformPoint(fixedFrame, f, p);
  };
  const people = [];
  for (const t of live.persons?.tracks || []) {
    const pos = toFixed(live.persons.header?.frame_id, t.pose.position);
    if (!pos) continue;
    const tfFrame = tf.lookup(fixedFrame, strip(live.persons.header?.frame_id) || fixedFrame);
    const vel = tfFrame
      ? compose({ x: 0, y: 0, yaw: tfFrame.yaw }, { x: t.velocity.x, y: t.velocity.y, yaw: 0 })
      : { x: 0, y: 0 };
    people.push({ id: t.track_id, role: t.role?.role ?? 0, x: pos.x, y: pos.y, vx: vel.x, vy: vel.y });
  }
  const predictions = [];
  for (const tr of live.predictions?.trajectories || []) {
    const pts = tr.points
      .map((p) => toFixed(live.predictions.header?.frame_id, p.position))
      .filter(Boolean);
    if (pts.length) predictions.push({ id: tr.track_id, role: tr.role?.role ?? 0, p: tr.probability, points: pts });
  }
  const plan = (live.plan?.poses || [])
    .map((ps) => toFixed(live.plan.header?.frame_id || ps.header?.frame_id, ps.pose.position))
    .filter(Boolean);
  return {
    robot: robot ? { x: robot.x, y: robot.y, yaw: robot.yaw } : null,
    people,
    predictions,
    plan,
    highlight: new Set(live.explanations[0]?.related_track_ids || []),
  };
}

export function replayScene(snapshot, trail = []) {
  return {
    robot: snapshot.pose ? { x: snapshot.pose.x, y: snapshot.pose.y, yaw: snapshot.pose.yaw ?? 0 } : null,
    people: (snapshot.humans?.people || []).map((h) => ({
      id: h.track_id, role: h.role ?? 0, x: h.x, y: h.y, vx: h.vx ?? 0, vy: h.vy ?? 0,
    })),
    predictions: [],
    plan: trail,
    highlight: new Set(snapshot.explanations?.at(-1)?.tracks || []),
  };
}

export { yawFromQuaternion };
