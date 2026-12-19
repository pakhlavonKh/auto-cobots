import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { cleanup, fireEvent, render, screen, waitFor } from '@testing-library/react';

// rosbridge is not available in unit tests: a fake Ros that never connects
vi.mock('roslib', () => {
  class Ros { constructor() { this.h = {}; } on(e, f) { this.h[e] = f; } close() {} connect() {} }
  class Topic { subscribe() {} unsubscribe() {} }
  return { default: { Ros, Topic } };
});

import App from './App.jsx';

const RUNS = [{ id: 1, name: 'nav/crossing_person/r1', kind: 'nav_smoke', scenario: 'crossing_person',
  goals_reached: 4, goals_total: 4, duration_s: 109, incidents: 1 }];
const REPLAY = [
  { type: 'pose', t: 10, x: 0, y: 0, yaw: 0 },
  { type: 'explanation', t: 11, action: 2, reason_code: 'YIELD_TO_CHILD', text: 'Yielding to a child', tracks: [1] },
  { type: 'pose', t: 12, x: 1, y: 0, yaw: 0 },
].map((e) => JSON.stringify(e)).join('\n');

function mockFetch({ ros = true } = {}) {
  const calls = [];
  global.fetch = vi.fn(async (url, opts = {}) => {
    calls.push({ url, opts });
    const json = (body, status = 200) => ({ ok: status < 400, status, statusText: '', json: async () => body, text: async () => JSON.stringify(body) });
    if (url === '/api/health') return json({ ok: true, ros, writes_enabled: true, live_run_id: null });
    if (url === '/api/runs') return json(RUNS);
    if (url.startsWith('/api/runs/1/replay')) return { ok: true, status: 200, text: async () => REPLAY };
    if (url.startsWith('/api/incidents')) return json([{ id: 5, t: 11, action: 2, reason_code: 'YIELD_TO_CHILD', risk_score: 0.7, text: 'Yielding to a child' }]);
    if (url === '/api/estop') return json({ ok: true, message: 'e-stop pressed' });
    return json({ detail: 'not found' }, 404);
  });
  return calls;
}

beforeEach(() => {
  HTMLCanvasElement.prototype.getContext = () => null; // jsdom has no canvas
  sessionStorage.clear();
  localStorage.clear();
});
afterEach(() => { cleanup(); vi.restoreAllMocks(); });

describe('App', () => {
  it('shows the live view and presses the e-stop without a token', async () => {
    const calls = mockFetch();
    render(<App />);
    const estop = await screen.findByRole('button', { name: 'EMERGENCY STOP' });
    await waitFor(() => expect(estop.disabled).toBe(false));
    expect(screen.getByRole('button', { name: 'Release e-stop' }).disabled).toBe(true); // no token yet
    fireEvent.click(estop);
    await screen.findByText(/E-stop: e-stop pressed/);
    const call = calls.find((c) => c.url === '/api/estop');
    expect(JSON.parse(call.opts.body)).toEqual({ pressed: true });
    expect(call.opts.headers.Authorization).toBeUndefined();
  });

  it('sends the token for release once one is entered', async () => {
    const calls = mockFetch();
    render(<App />);
    fireEvent.change(await screen.findByPlaceholderText('AUTOCOBOTS_API_TOKEN'), { target: { value: 'tok' } });
    const release = screen.getByRole('button', { name: 'Release e-stop' });
    await waitFor(() => expect(release.disabled).toBe(false));
    fireEvent.click(release);
    await waitFor(() => expect(calls.some((c) => c.url === '/api/estop')).toBe(true));
    const call = calls.find((c) => c.url === '/api/estop');
    expect(call.opts.headers.Authorization).toBe('Bearer tok');
    expect(JSON.parse(call.opts.body)).toEqual({ pressed: false });
  });

  it('disables commands when the backend has no ROS', async () => {
    mockFetch({ ros: false });
    render(<App />);
    await screen.findByText(/Backend not connected to ROS/);
    expect(screen.getByRole('button', { name: 'EMERGENCY STOP' }).disabled).toBe(true);
  });

  it('lists runs, opens a replay and shows incidents', async () => {
    mockFetch();
    render(<App />);
    fireEvent.click(screen.getByRole('button', { name: /Runs/ }));
    fireEvent.click(await screen.findByText('crossing_person/r1'));
    await screen.findByText('Incidents (1)');
    expect(screen.getByLabelText('Replay time')).toBeTruthy();
    fireEvent.change(screen.getByLabelText('Replay time'), { target: { value: '12' } });
    await screen.findByText('Yielding to a child', { selector: '.feed div' });
    expect(screen.getByText('0:02.0 / 0:02.0')).toBeTruthy();
  });
});
