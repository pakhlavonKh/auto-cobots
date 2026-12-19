import { describe, expect, it } from 'vitest';

import { TfBuffer, compose, invert, yawFromQuaternion } from './tf.js';
import { fitView, gridBounds, gridToRgba, pointsBounds } from './map.js';
import { actionName, parseJsonString, parseNavState, parseSafetyState, riskLevel } from './labels.js';
import { buildTimeline, ndjsonParser } from './api.js';
import { applyMessage, SUBSCRIPTIONS } from './useRos.js';
import { liveScene, replayScene } from './scene.js';

const q = (yaw) => ({ x: 0, y: 0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) });
const tfMsg = (parent, child, x, y, yaw) => ({
  transforms: [{ header: { frame_id: parent, stamp: { sec: 1, nanosec: 0 } }, child_frame_id: child,
    transform: { translation: { x, y, z: 0 }, rotation: q(yaw) } }],
});

describe('tf', () => {
  it('yaw from quaternion', () => {
    expect(yawFromQuaternion(q(1.2))).toBeCloseTo(1.2);
    expect(yawFromQuaternion(undefined)).toBe(0);
  });
  it('compose / invert round trip', () => {
    const a = { x: 1, y: 2, yaw: 0.7 };
    const r = compose(a, invert(a));
    expect(r.x).toBeCloseTo(0);
    expect(r.y).toBeCloseTo(0);
    expect(r.yaw).toBeCloseTo(0);
  });
  it('looks up a chain map -> odom -> base_link', () => {
    const tf = new TfBuffer();
    tf.add(tfMsg('map', 'odom', 1, 0, Math.PI / 2));
    tf.add(tfMsg('/odom', 'base_link', 2, 0, 0)); // leading slash tolerated
    const p = tf.lookup('map', 'base_link');
    expect(p.x).toBeCloseTo(1);
    expect(p.y).toBeCloseTo(2);
    expect(p.yaw).toBeCloseTo(Math.PI / 2);
    const back = tf.lookup('base_link', 'map');
    expect(compose(p, back).x).toBeCloseTo(0);
    expect(tf.transformPoint('map', 'base_link', { x: 1, y: 0 }).y).toBeCloseTo(3);
    expect(tf.frames()).toEqual(['base_link', 'map', 'odom']);
  });
  it('returns null for disconnected frames', () => {
    const tf = new TfBuffer();
    tf.add(tfMsg('odom', 'base_link', 0, 0, 0));
    expect(tf.lookup('map', 'base_link')).toBeNull();
    expect(tf.lookup('map', 'map')).toEqual({ x: 0, y: 0, yaw: 0 });
  });
});

describe('map', () => {
  const grid = { info: { width: 2, height: 2, resolution: 0.5, origin: { position: { x: -1, y: -1 } } },
    data: [0, 100, -1, 50] };
  it('renders occupancy with +y up', () => {
    const px = gridToRgba(grid);
    // data row 0 (y low) goes to the bottom image row (index 2..3)
    expect(px[2 * 4]).toBe(255); // free
    expect(px[3 * 4]).toBe(40); // occupied
    expect(px[0]).toBe(205); // unknown
  });
  it('bounds and view fitting', () => {
    expect(gridBounds(grid)).toEqual({ minX: -1, minY: -1, maxX: 0, maxY: 0 });
    expect(pointsBounds([], 1)).toEqual({ minX: -5, minY: -5, maxX: 5, maxY: 5 });
    const v = fitView({ minX: 0, minY: 0, maxX: 10, maxY: 5 }, 220, 120, 10);
    const c = v.toCanvas(0, 0);
    const w = v.toWorld(c.x, c.y);
    expect(w.x).toBeCloseTo(0);
    expect(w.y).toBeCloseTo(0);
    expect(v.toCanvas(0, 5).y).toBeLessThan(c.y); // +y is up on screen
  });
});

describe('labels', () => {
  it('parses safety state text', () => {
    expect(parseSafetyState('LIMITED risk,hold')).toEqual({ state: 'LIMITED', reasons: ['risk', 'hold'] });
    expect(parseSafetyState('OK')).toEqual({ state: 'OK', reasons: [] });
  });
  it('parses the human-aware navigation state', () => {
    const s = parseNavState('YIELD cap=0.05 track=3 role=child clearance=0.9 reason=path');
    expect(s).toEqual({ action: 'YIELD', cap: 0.05, track: 3, role: 'child', clearance: 0.9, reason: 'path' });
    expect(parseNavState('CLEAR track=None').track).toBeNull();
    expect(parseNavState('garbage')).toBeNull();
  });
  it('json profile and names', () => {
    expect(parseJsonString({ data: '{"active_profile":"cautious"}' }).active_profile).toBe('cautious');
    expect(parseJsonString({ data: 'nope' })).toBeNull();
    expect(actionName(5)).toBe('EMERGENCY_STOP');
    expect(riskLevel(9).name).toBe('NONE');
  });
});

describe('replay', () => {
  it('ndjson parser handles split chunks', () => {
    const out = [];
    const p = ndjsonParser((e) => out.push(e));
    p.push('{"a":1}\n{"a"');
    p.push(':2}\n');
    p.push('{"a":3}');
    p.end();
    expect(out.map((e) => e.a)).toEqual([1, 2, 3]);
  });
  it('timeline returns the last state at t', () => {
    const tl = buildTimeline([
      { type: 'pose', t: 1, x: 0, y: 0, yaw: 0 },
      { type: 'humans', t: 1, people: [{ track_id: 1, role: 3, x: 1, y: 1 }] },
      { type: 'pose', t: 2, x: 1, y: 0, yaw: 0 },
      { type: 'explanation', t: 2.5, action: 2, tracks: [1] },
      { type: 'pose', t: 3, x: 2, y: 0, yaw: 0 },
    ]);
    expect([tl.t0, tl.t1]).toEqual([1, 3]);
    expect(tl.at(2.7).pose.x).toBe(1);
    expect(tl.at(2.7).explanations).toHaveLength(1);
    expect(tl.at(0.5).pose).toBeNull();
    const scene = replayScene(tl.at(3), tl.poses);
    expect(scene.robot.x).toBe(2);
    expect(scene.people[0].role).toBe(3);
    expect(scene.highlight.has(1)).toBe(true);
  });
});

describe('live state', () => {
  it('only subscribes to allowlisted topics, never cmd_vel', () => {
    const names = SUBSCRIPTIONS.map((s) => s.name);
    expect(names).toContain('/safety/explanations');
    expect(names.some((n) => n.includes('cmd_vel') || n.startsWith('/ground_truth'))).toBe(false);
  });
  it('builds a scene in the fixed frame', () => {
    const tf = new TfBuffer();
    let s = { explanations: [], tfVersion: 0 };
    s = applyMessage(s, 'tf', tfMsg('map', 'odom', 1, 1, 0), tf);
    s = applyMessage(s, 'tf', tfMsg('odom', 'base_link', 1, 0, 0), tf);
    s = applyMessage(s, 'persons', { header: { frame_id: 'odom' }, tracks: [
      { track_id: 7, role: { role: 3 }, pose: { position: { x: 2, y: 0 } }, velocity: { x: 0.5, y: 0 } }] }, tf);
    s = applyMessage(s, 'explanation', { action: 4, reason_code: 'CHILD_IN_PATH', related_track_ids: [7] }, tf);
    s = applyMessage(s, 'safety_state', { data: 'STOP risk' }, tf);
    s = applyMessage(s, 'human_aware', { data: 'SLOW cap=0.3 track=7' }, tf);
    expect(s.tfVersion).toBe(2);
    const scene = liveScene(s, tf, 'map', 'base_link');
    expect(scene.robot).toMatchObject({ x: 2, y: 1 });
    expect(scene.people[0]).toMatchObject({ id: 7, role: 3, x: 3, y: 1 });
    expect(scene.highlight.has(7)).toBe(true);
    expect(s.safetyState.state).toBe('STOP');
    expect(s.humanAware.action).toBe('SLOW');
  });
  it('keeps at most 50 explanations', () => {
    const tf = new TfBuffer();
    let s = { explanations: [], tfVersion: 0 };
    for (let i = 0; i < 60; i += 1) s = applyMessage(s, 'explanation', { action: 1, i }, tf);
    expect(s.explanations).toHaveLength(50);
    expect(s.explanations[0].i).toBe(59);
  });
});
