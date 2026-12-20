// rosbridge connection + live state for the dashboard (#54).
// Only topics in autocobots_bridge/allowlist.py are subscribed; commands go through the
// REST API (token + audit log), not through rosbridge.
import { useEffect, useRef, useState } from 'react';
import ROSLIB from 'roslib';

import { TfBuffer } from './tf.js';
import { parseJsonString, parseNavState, parseSafetyState } from './labels.js';

export const DEFAULT_ROSBRIDGE_URL = `ws://${
  typeof window !== 'undefined' && window.location.hostname ? window.location.hostname : '127.0.0.1'
}:9090`;

export const SUBSCRIPTIONS = [
  { key: 'map', name: '/map', type: 'nav_msgs/msg/OccupancyGrid', throttle: 2000 },
  { key: 'tf', name: '/tf', type: 'tf2_msgs/msg/TFMessage', throttle: 50 },
  { key: 'tf_static', name: '/tf_static', type: 'tf2_msgs/msg/TFMessage', queue: 20 },
  { key: 'plan', name: '/plan', type: 'nav_msgs/msg/Path', throttle: 500 },
  { key: 'persons', name: '/perception/classified_persons',
    type: 'autocobots_interfaces/msg/TrackedPersonArray', throttle: 100 },
  { key: 'predictions', name: '/prediction/trajectories',
    type: 'autocobots_interfaces/msg/PredictedTrajectoryArray', throttle: 200 },
  { key: 'risk', name: '/safety/risk', type: 'autocobots_interfaces/msg/RiskAssessment',
    throttle: 100 },
  { key: 'explanation', name: '/safety/explanations',
    type: 'autocobots_interfaces/msg/SafetyExplanation', queue: 20 },
  { key: 'safety_state', name: '/safety/state', type: 'std_msgs/msg/String' },
  { key: 'profile', name: '/safety/active_profile', type: 'std_msgs/msg/String' },
  { key: 'human_aware', name: '/navigation/human_aware_state', type: 'std_msgs/msg/String',
    throttle: 200 },
  { key: 'speed_limit', name: '/speed_limit', type: 'nav2_msgs/msg/SpeedLimit' },
];

export const MAX_EXPLANATIONS = 50;

const initial = () => ({
  map: null, plan: null, persons: null, predictions: null, risk: null,
  safetyState: null, profile: null, humanAware: null, speedLimit: null,
  explanations: [], tfVersion: 0, lastMessage: null,
});

// Pure reducer: apply one message to the live state (unit tested).
export function applyMessage(state, key, msg, tf) {
  const now = Date.now();
  switch (key) {
    case 'tf':
    case 'tf_static':
      tf.add(msg);
      return { ...state, tfVersion: state.tfVersion + 1, lastMessage: now };
    case 'map':
      return { ...state, map: msg, lastMessage: now };
    case 'plan':
      return { ...state, plan: msg, lastMessage: now };
    case 'persons':
      return { ...state, persons: msg, lastMessage: now };
    case 'predictions':
      return { ...state, predictions: msg, lastMessage: now };
    case 'risk':
      return { ...state, risk: msg, lastMessage: now };
    case 'explanation':
      return {
        ...state,
        explanations: [{ ...msg, receivedAt: now }, ...state.explanations].slice(0, MAX_EXPLANATIONS),
        lastMessage: now,
      };
    case 'safety_state':
      return { ...state, safetyState: parseSafetyState(msg.data), lastMessage: now };
    case 'profile':
      return { ...state, profile: parseJsonString(msg) ?? { active_profile: msg.data }, lastMessage: now };
    case 'human_aware':
      return { ...state, humanAware: parseNavState(msg.data), lastMessage: now };
    case 'speed_limit':
      return { ...state, speedLimit: msg, lastMessage: now };
    default:
      return state;
  }
}

export function useRos(url, enabled = true) {
  const [status, setStatus] = useState('disconnected');
  const [error, setError] = useState('');
  const [live, setLive] = useState(initial);
  const tfRef = useRef(new TfBuffer());
  const pending = useRef([]);

  useEffect(() => {
    if (!enabled || !url) return undefined;
    tfRef.current = new TfBuffer();
    setLive(initial());
    const ros = new ROSLIB.Ros({ url });
    let retry = null;
    let closed = false;
    setStatus('connecting');
    ros.on('connection', () => { setStatus('connected'); setError(''); });
    ros.on('error', () => setError(`cannot reach rosbridge at ${url}`));
    ros.on('close', () => {
      setStatus('disconnected');
      if (!closed) retry = setTimeout(() => { try { ros.connect(url); } catch { /* retry later */ } }, 3000);
    });

    // batch updates (20 Hz) so a fast /tf does not re-render per message; setTimeout keeps
    // working in background tabs, unlike requestAnimationFrame
    let timer = null;
    const flush = () => {
      timer = null;
      const batch = pending.current;
      pending.current = [];
      setLive((s) => batch.reduce((acc, [k, m]) => applyMessage(acc, k, m, tfRef.current), s));
    };
    const topics = SUBSCRIPTIONS.map((s) => {
      const t = new ROSLIB.Topic({
        ros, name: s.name, messageType: s.type, throttle_rate: s.throttle || 0,
        queue_length: s.queue || 1,
      });
      t.subscribe((msg) => {
        pending.current.push([s.key, msg]);
        if (timer === null) timer = setTimeout(flush, 50);
      });
      return t;
    });
    return () => {
      closed = true;
      clearTimeout(retry);
      clearTimeout(timer);
      pending.current = [];
      topics.forEach((t) => t.unsubscribe());
      ros.close();
    };
  }, [url, enabled]);

  return { status, error, live, tf: tfRef.current };
}
