import { useCallback, useEffect, useMemo, useState } from 'react';

import Controls from './components/Controls.jsx';
import MapView from './components/MapView.jsx';
import {
  ExplanationFeed, Legend, PeopleList, RiskGauge, SafetyStatus,
} from './components/Panels.jsx';
import RunsView from './components/RunsView.jsx';
import { api } from './lib/api.js';
import { liveScene } from './lib/scene.js';
import { DEFAULT_ROSBRIDGE_URL, useRos } from './lib/useRos.js';

const load = (k, d) => {
  try { return localStorage.getItem(k) || d; } catch { return d; }
};
const save = (k, v) => {
  try { localStorage.setItem(k, v); } catch { /* ignore */ }
};

export default function App() {
  const [tab, setTab] = useState('live');
  const [url, setUrl] = useState(load('autocobots_ws', DEFAULT_ROSBRIDGE_URL));
  const [fixedFrame, setFixedFrame] = useState(load('autocobots_fixed', 'map'));
  const [baseFrame, setBaseFrame] = useState(load('autocobots_base', 'base_link'));
  const [health, setHealth] = useState(null);
  const [toast, setToast] = useState(null);
  const { status, error, live, tf } = useRos(url, tab === 'live');

  const refreshHealth = useCallback(() => {
    api('/api/health').then(setHealth).catch(() => setHealth(null));
  }, []);
  useEffect(() => {
    refreshHealth();
    const id = setInterval(refreshHealth, 5000);
    return () => clearInterval(id);
  }, [refreshHealth]);

  useEffect(() => {
    if (!toast) return undefined;
    const id = setTimeout(() => setToast(null), 5000);
    return () => clearTimeout(id);
  }, [toast]);

  // eslint-disable-next-line react-hooks/exhaustive-deps
  const scene = useMemo(() => liveScene(live, tf, fixedFrame, baseFrame), [live, fixedFrame, baseFrame]);
  const frames = useMemo(() => tf.frames(), [live.tfVersion]); // eslint-disable-line react-hooks/exhaustive-deps

  return (
    <div className="app">
      <header>
        <h1>AutoCobots Control Center</h1>
        <nav>
          <button type="button" className={tab === 'live' ? 'active' : ''} onClick={() => setTab('live')}>Live</button>
          <button type="button" className={tab === 'runs' ? 'active' : ''} onClick={() => setTab('runs')}>Runs &amp; incidents</button>
        </nav>
        <div className="status">
          <span className={`dot ${status}`} title={error || status} /> rosbridge {status}
          <span className={`dot ${health ? 'connected' : 'disconnected'}`} /> API {health ? (health.ros ? 'ROS' : 'no ROS') : 'offline'}
        </div>
      </header>

      {toast && <div className={`toast ${toast.ok ? 'ok' : 'danger'}`} role="status">{toast.text}</div>}

      {tab === 'live' ? (
        <main className="live">
          <section className="card">
            <div className="row spread settings">
              <label>rosbridge <input value={url} onChange={(e) => { setUrl(e.target.value); save('autocobots_ws', e.target.value); }} /></label>
              <label>fixed frame
                <input list="frames" value={fixedFrame}
                  onChange={(e) => { setFixedFrame(e.target.value); save('autocobots_fixed', e.target.value); }} />
              </label>
              <label>robot frame
                <input list="frames" value={baseFrame}
                  onChange={(e) => { setBaseFrame(e.target.value); save('autocobots_base', e.target.value); }} />
              </label>
              <datalist id="frames">{frames.map((f) => <option key={f} value={f} />)}</datalist>
            </div>
            {error && status !== 'connected' && <p className="muted small">{error}. Is the bridge running? (ros2 launch autocobots_bridge bridge.launch.py)</p>}
            {status === 'connected' && !scene.robot && <p className="muted small">No transform {fixedFrame} → {baseFrame} yet.</p>}
            <MapView grid={live.map} scene={scene} label="Live map" />
            <Legend />
          </section>
          <div className="side">
            <Controls health={health} profile={live.profile} onResult={(r) => { setToast(r); refreshHealth(); }} />
            <SafetyStatus safetyState={live.safetyState} profile={live.profile}
              speedLimit={live.speedLimit} humanAware={live.humanAware} />
            <RiskGauge risk={live.risk} />
            <PeopleList people={scene.people} />
            <ExplanationFeed items={live.explanations} />
          </div>
        </main>
      ) : (
        <main><RunsView health={health} onResult={setToast} /></main>
      )}
    </div>
  );
}
