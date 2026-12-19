import { afterEach, describe, expect, it, vi } from 'vitest';
import { cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';

import MapView from './MapView.jsx';
import Controls from './Controls.jsx';
import { ExplanationFeed, RiskGauge, SafetyStatus } from './Panels.jsx';

afterEach(() => { cleanup(); vi.restoreAllMocks(); sessionStorage.clear(); });

// records canvas calls so the drawing can be checked without a real canvas
function recordingContext() {
  const calls = [];
  const ctx = new Proxy({}, {
    get(target, prop) {
      if (prop in target) return target[prop];
      return (...args) => { calls.push([prop, ...args]); };
    },
    set(target, prop, value) { target[prop] = value; calls.push([`set:${String(prop)}`, value]); return true; },
  });
  return { ctx, calls };
}

describe('MapView', () => {
  it('draws the robot, people with role colours, predictions and the plan', () => {
    const { ctx, calls } = recordingContext();
    vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockReturnValue(ctx);
    const scene = {
      robot: { x: 0, y: 0, yaw: 0.5 },
      people: [{ id: 3, role: 3, x: 2, y: 1, vx: 0, vy: -0.5 }, { id: 4, role: 1, x: -1, y: 2, vx: 0, vy: 0 }],
      predictions: [{ id: 3, role: 3, p: 1, points: [{ x: 2, y: 1 }, { x: 2, y: 0 }] }],
      plan: [{ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 2, y: 0 }],
      highlight: new Set([3]),
    };
    render(<MapView scene={scene} label="test map" />);
    expect(screen.getByRole('img', { name: 'test map' })).toBeTruthy();
    const fills = calls.filter((c) => c[0] === 'set:fillStyle').map((c) => c[1]);
    expect(fills).toContain('#eb5757'); // child
    expect(fills).toContain('#2f80ed'); // worker
    expect(fills).toContain('#27ae60'); // robot
    expect(calls.some((c) => c[0] === 'rotate' && Math.abs(c[1] + 0.5) < 1e-9)).toBe(true);
    expect(calls.filter((c) => c[0] === 'setLineDash').length).toBeGreaterThan(0); // dashed plan
    expect(calls.filter((c) => c[0] === 'fillText').map((c) => c[1])).toEqual(
      expect.arrayContaining(['#3', '#4', '1 m']));
  });

  it('renders an occupancy grid when one is given', () => {
    const { ctx, calls } = recordingContext();
    vi.spyOn(HTMLCanvasElement.prototype, 'getContext').mockReturnValue(ctx);
    globalThis.ImageData = globalThis.ImageData || class { constructor(d, w, h) { Object.assign(this, { d, w, h }); } };
    const grid = { info: { width: 4, height: 2, resolution: 0.5, origin: { position: { x: 0, y: 0 } } },
      data: [0, 0, 100, -1, 0, 50, 0, 0] };
    render(<MapView grid={grid} scene={{ people: [], predictions: [], plan: [] }} />);
    expect(calls.some((c) => c[0] === 'putImageData')).toBe(true);
    expect(calls.some((c) => c[0] === 'drawImage')).toBe(true);
  });
});

describe('Controls', () => {
  const okFetch = () => vi.fn(async () => ({ ok: true, status: 200, json: async () => ({ ok: true, message: 'set' }) }));

  it('applies a behaviour profile with the token', async () => {
    global.fetch = okFetch();
    const onResult = vi.fn();
    render(<Controls health={{ ros: true, writes_enabled: true }} profile={{ active_profile: 'default' }} onResult={onResult} />);
    fireEvent.change(screen.getByPlaceholderText('AUTOCOBOTS_API_TOKEN'), { target: { value: 'tok' } });
    fireEvent.change(screen.getByLabelText('Behaviour profile'), { target: { value: 'child_zone' } });
    fireEvent.click(screen.getByRole('button', { name: 'Apply' }));
    await waitFor(() => expect(onResult).toHaveBeenCalledWith({ ok: true, text: 'Profile: set' }));
    const [url, opts] = global.fetch.mock.calls[0];
    expect(url).toBe('/api/profile');
    expect(JSON.parse(opts.body)).toEqual({ profile: 'child_zone' });
    expect(opts.headers.Authorization).toBe('Bearer tok');
    expect(sessionStorage.getItem('autocobots_api_token')).toBe('tok');
  });

  it('reports a refused command', async () => {
    global.fetch = vi.fn(async () => ({ ok: false, status: 401, statusText: 'Unauthorized',
      json: async () => ({ detail: 'missing or wrong bearer token' }) }));
    const onResult = vi.fn();
    sessionStorage.setItem('autocobots_api_token', 'wrong');
    render(<Controls health={{ ros: true, writes_enabled: true }} onResult={onResult} />);
    fireEvent.click(screen.getByRole('button', { name: 'Reset latch' }));
    await waitFor(() => expect(onResult).toHaveBeenCalledWith(
      { ok: false, text: 'Reset: missing or wrong bearer token' }));
  });

  it('warns when the backend has no token configured', () => {
    render(<Controls health={{ ros: true, writes_enabled: false }} />);
    expect(screen.getByText(/only the e-stop works/)).toBeTruthy();
    expect(screen.getByRole('button', { name: 'EMERGENCY STOP' }).disabled).toBe(false);
  });
});

describe('Panels', () => {
  it('risk gauge shows level, distance and hides a negative TTC', () => {
    render(<RiskGauge risk={{ level: 4, risk_score: 0.9, min_distance_m: 0.42, time_to_collision_s: -1 }} />);
    expect(screen.getByText('CRITICAL')).toBeTruthy();
    expect(screen.getByText('0.42 m')).toBeTruthy();
    expect(screen.getAllByText('–').length).toBeGreaterThan(0);
  });

  it('safety status shows state, reasons and the navigation decision', () => {
    render(<SafetyStatus safetyState={{ state: 'ESTOP', reasons: ['operator'] }}
      profile={{ active_profile: 'cautious' }} speedLimit={{ speed_limit: 0 }}
      humanAware={{ action: 'YIELD', track: 3 }} />);
    expect(screen.getByTestId('safety-state').className).toContain('danger');
    expect(screen.getByText('operator')).toBeTruthy();
    expect(screen.getByText('none')).toBeTruthy(); // 0 = no limit
    expect(screen.getByText('YIELD (#3)')).toBeTruthy();
  });

  it('decision feed colours by severity', () => {
    const { container } = render(<ExplanationFeed t0={10} items={[
      { t: 15, action: 5, reason_code: 'ESTOP', text: 'Operator e-stop' },
      { t: 12, action: 1, reason_code: 'HUMAN_NEARBY', text: 'Slowing' },
    ]} />);
    const items = container.querySelectorAll('li');
    expect([...items].map((li) => li.className)).toEqual(['danger', 'info']);
    expect(screen.getByText('0:05.0')).toBeTruthy();
  });
});
