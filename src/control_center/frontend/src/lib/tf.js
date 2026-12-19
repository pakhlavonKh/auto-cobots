// Minimal 2-D TF buffer (#54). The Control Center only needs planar poses, so every
// transform is reduced to (x, y, yaw). Built from /tf and /tf_static messages as they
// arrive over rosbridge; no tf2_web_republisher needed.

export function yawFromQuaternion(q) {
  const { x = 0, y = 0, z = 0, w = 1 } = q || {};
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
}

const strip = (f) => (f || '').replace(/^\/+/, '');

// a ∘ b: pose b expressed in a's parent frame
export function compose(a, b) {
  const c = Math.cos(a.yaw);
  const s = Math.sin(a.yaw);
  return { x: a.x + c * b.x - s * b.y, y: a.y + s * b.x + c * b.y, yaw: a.yaw + b.yaw };
}

export function invert(a) {
  const c = Math.cos(a.yaw);
  const s = Math.sin(a.yaw);
  return { x: -(c * a.x + s * a.y), y: -(-s * a.x + c * a.y), yaw: -a.yaw };
}

export const IDENTITY = Object.freeze({ x: 0, y: 0, yaw: 0 });

export class TfBuffer {
  constructor() {
    this.edges = new Map(); // child -> { parent, tf, stamp }
  }

  // msg: tf2_msgs/TFMessage
  add(msg) {
    for (const t of msg?.transforms || []) {
      const child = strip(t.child_frame_id);
      const parent = strip(t.header?.frame_id);
      if (!child || !parent || child === parent) continue;
      const tr = t.transform?.translation || {};
      this.edges.set(child, {
        parent,
        tf: { x: tr.x || 0, y: tr.y || 0, yaw: yawFromQuaternion(t.transform?.rotation) },
        stamp: (t.header?.stamp?.sec || 0) + (t.header?.stamp?.nanosec || 0) * 1e-9,
      });
    }
  }

  frames() {
    const set = new Set();
    for (const [c, e] of this.edges) {
      set.add(c);
      set.add(e.parent);
    }
    return [...set].sort();
  }

  // transform of `frame` relative to its root, plus the chain of frames walked
  _toRoot(frame) {
    let tf = IDENTITY;
    const chain = [frame];
    let cur = frame;
    for (let i = 0; i < 64 && this.edges.has(cur); i += 1) {
      const e = this.edges.get(cur);
      tf = compose(e.tf, tf);
      cur = e.parent;
      chain.push(cur);
    }
    return { tf, root: cur, chain };
  }

  // Pose of `source` frame's origin expressed in `target`; null if not connected.
  lookup(target, source) {
    target = strip(target);
    source = strip(source);
    if (!target || !source) return null;
    if (target === source) return IDENTITY;
    const a = this._toRoot(source);
    const b = this._toRoot(target);
    if (a.root !== b.root) return null;
    return compose(invert(b.tf), a.tf);
  }

  // Point {x, y} given in `source` -> `target`; null if not connected.
  transformPoint(target, source, p) {
    const tf = this.lookup(target, source);
    if (!tf) return null;
    const r = compose(tf, { x: p.x, y: p.y, yaw: 0 });
    return { x: r.x, y: r.y };
  }
}
