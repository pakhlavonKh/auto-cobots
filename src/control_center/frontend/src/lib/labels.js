// Names and colours shared by the views (#54). Values mirror autocobots_interfaces.

export const ROLES = {
  0: { name: 'Unknown', color: '#9aa3ad' },
  1: { name: 'Worker', color: '#2f80ed' },
  2: { name: 'Visitor', color: '#f2994a' },
  3: { name: 'Child', color: '#eb5757' },
};
export const role = (r) => ROLES[r] || ROLES[0];

export const ACTIONS = ['CONTINUE', 'SLOW_DOWN', 'YIELD', 'REROUTE', 'STOP', 'EMERGENCY_STOP'];
export const actionName = (a) => ACTIONS[a] ?? `ACTION_${a}`;
export const actionSeverity = (a) =>
  a >= 4 ? 'danger' : a >= 2 ? 'warn' : a === 1 ? 'info' : 'ok';

export const RISK_LEVELS = [
  { name: 'NONE', color: '#27ae60' },
  { name: 'LOW', color: '#8bc34a' },
  { name: 'MEDIUM', color: '#f2c94c' },
  { name: 'HIGH', color: '#f2994a' },
  { name: 'CRITICAL', color: '#eb5757' },
];
export const riskLevel = (l) => RISK_LEVELS[l] || RISK_LEVELS[0];

// /safety/state: "<STATE> <reason,reason>" (safety_layer_node.py)
export function parseSafetyState(text) {
  const [state = '', reasons = ''] = (text || '').trim().split(/\s+/, 2);
  return { state, reasons: reasons ? reasons.split(',') : [] };
}
export const SAFETY_STATE_SEVERITY = {
  OK: 'ok', LIMITED: 'info', STOP: 'warn', FAULT: 'danger', ESTOP: 'danger',
};

// /navigation/human_aware_state (#48): "SLOW cap=0.30 track=2 role=child clearance=1.2 reason=..."
export function parseNavState(text) {
  const parts = (text || '').trim().split(/\s+/);
  const action = (parts[0] || '').toUpperCase();
  if (!['CLEAR', 'SLOW', 'YIELD'].includes(action)) return null;
  const kv = {};
  for (const p of parts.slice(1)) {
    const i = p.indexOf('=');
    if (i > 0) kv[p.slice(0, i)] = p.slice(i + 1);
  }
  const num = (v) => (v === undefined || v === 'None' || v === '' ? null : Number(v));
  return {
    action, cap: num(kv.cap), track: num(kv.track), role: kv.role || 'unknown',
    clearance: num(kv.clearance), reason: kv.reason || '',
  };
}

// /safety/active_profile is JSON in a std_msgs/String
export function parseJsonString(msg) {
  try {
    return JSON.parse(msg?.data ?? msg);
  } catch {
    return null;
  }
}

export function fmt(v, digits = 2, unit = '') {
  if (v === null || v === undefined || Number.isNaN(v)) return '–';
  return `${Number(v).toFixed(digits)}${unit}`;
}

export function fmtTime(t0, t) {
  if (t === null || t === undefined) return '–';
  const s = Math.max(0, t - (t0 ?? 0));
  const m = Math.floor(s / 60);
  return `${m}:${(s - m * 60).toFixed(1).padStart(4, '0')}`;
}
