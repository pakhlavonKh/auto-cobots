import { useEffect, useMemo, useRef, useState } from 'react';

import MapView from './MapView.jsx';
import { ExplanationFeed, Legend, RiskGauge } from './Panels.jsx';
import { api, buildTimeline, fetchReplay } from '../lib/api.js';
import { actionName, actionSeverity, fmt, fmtTime } from '../lib/labels.js';
import { replayScene } from '../lib/scene.js';

const SPEEDS = [0.5, 1, 2, 5, 10];

export default function RunsView({ health, onResult }) {
  const [runs, setRuns] = useState([]);
  const [selected, setSelected] = useState(null);
  const [timeline, setTimeline] = useState(null);
  const [t, setT] = useState(0);
  const [playing, setPlaying] = useState(false);
  const [speed, setSpeed] = useState(2);
  const [incidents, setIncidents] = useState([]);
  const [loading, setLoading] = useState(false);
  const timer = useRef(null);

  const loadRuns = () => api('/api/runs').then(setRuns).catch((e) => onResult?.({ ok: false, text: e.message }));
  useEffect(() => { loadRuns(); }, []); // eslint-disable-line react-hooks/exhaustive-deps

  const importRuns = async () => {
    try {
      const r = await api('/api/runs/import', { method: 'POST', auth: true });
      onResult?.({ ok: true, text: `Imported ${Object.keys(r.imported).length} run(s)` });
      loadRuns();
    } catch (e) {
      onResult?.({ ok: false, text: `Import: ${e.message}` });
    }
  };

  const open = async (run) => {
    setPlaying(false);
    setSelected(run);
    setTimeline(null);
    setLoading(true);
    try {
      const [events, inc] = await Promise.all([
        fetchReplay(run.id),
        api(`/api/incidents?run_id=${run.id}&limit=1000`),
      ]);
      const tl = buildTimeline(events);
      setTimeline(tl);
      setIncidents(inc);
      setT(tl.t0);
    } catch (e) {
      onResult?.({ ok: false, text: e.message });
    } finally {
      setLoading(false);
    }
  };

  useEffect(() => {
    if (!playing || !timeline) return undefined;
    const step = 0.1;
    timer.current = setInterval(() => {
      setT((cur) => {
        const next = cur + step * speed;
        if (next >= timeline.t1) {
          setPlaying(false);
          return timeline.t1;
        }
        return next;
      });
    }, step * 1000);
    return () => clearInterval(timer.current);
  }, [playing, speed, timeline]);

  const snapshot = useMemo(() => (timeline ? timeline.at(t) : null), [timeline, t]);
  const trail = useMemo(
    () => (timeline ? timeline.poses.filter((p) => p.t <= t) : []),
    [timeline, t],
  );
  const extent = useMemo(() => (timeline ? timeline.poses : []), [timeline]);

  return (
    <div className="runs">
      <section className="card run-list" aria-label="Runs">
        <div className="row spread">
          <h3>Recorded runs</h3>
          <span className="row">
            <button type="button" onClick={loadRuns}>Refresh</button>
            <button type="button" disabled={!health?.writes_enabled} onClick={importRuns}
              title="POST /api/runs/import (token)">Import</button>
          </span>
        </div>
        {runs.length === 0 && <p className="muted">No runs yet. Run scripts/nav_smoke_test.sh, then Import.</p>}
        <table>
          <thead><tr><th>Run</th><th>Scenario</th><th>Goals</th><th>Duration</th><th>Incidents</th></tr></thead>
          <tbody>
            {runs.map((r) => (
              <tr key={r.id} className={selected?.id === r.id ? 'selected' : ''} onClick={() => open(r)}>
                <td title={r.name}>{r.name.split('/').slice(-2).join('/')}</td>
                <td>{r.scenario || r.kind}</td>
                <td>{r.goals_total != null ? `${r.goals_reached}/${r.goals_total}` : '–'}</td>
                <td>{fmt(r.duration_s, 0, ' s')}</td>
                <td>{r.incidents}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </section>

      {selected && (
        <div className="replay">
          <section className="card">
            <div className="row spread">
              <h3>Replay: {selected.name}</h3>
              {loading && <span className="muted">loading…</span>}
            </div>
            {timeline && (
              <>
                <MapView scene={replayScene(snapshot, trail)} extraBounds={extent}
                  label={`Replay of ${selected.name}`} />
                <Legend />
                <div className="row player">
                  <button type="button" onClick={() => {
                    if (t >= timeline.t1) setT(timeline.t0);
                    setPlaying((p) => !p);
                  }}>{playing ? 'Pause' : 'Play'}</button>
                  <input type="range" aria-label="Replay time" min={timeline.t0} max={timeline.t1}
                    step="0.1" value={t} onChange={(e) => setT(Number(e.target.value))} />
                  <span className="mono">{fmtTime(timeline.t0, t)} / {fmtTime(timeline.t0, timeline.t1)}</span>
                  <select aria-label="Replay speed" value={speed} onChange={(e) => setSpeed(Number(e.target.value))}>
                    {SPEEDS.map((s) => <option key={s} value={s}>{s}×</option>)}
                  </select>
                </div>
              </>
            )}
          </section>
          {timeline && (
            <div className="side">
              {timeline.hasRisk && <RiskGauge risk={snapshot?.risk} />}
              <ExplanationFeed items={[...(snapshot?.explanations || [])].reverse()} t0={timeline.t0}
                title="Decisions so far" />
            </div>
          )}
          <section className="card incidents" aria-label="Incidents">
            <h3>Incidents ({incidents.length})</h3>
            <table>
              <thead><tr><th>Time</th><th>Action</th><th>Reason</th><th>Risk</th><th>Text</th></tr></thead>
              <tbody>
                {incidents.map((e) => (
                  <tr key={e.id} className={actionSeverity(e.action)}
                    onClick={() => { setPlaying(false); setT(e.t); }}>
                    <td className="mono">{fmtTime(timeline?.t0, e.t)}</td>
                    <td>{actionName(e.action)}</td>
                    <td>{e.reason_code}</td>
                    <td>{fmt(e.risk_score, 2)}</td>
                    <td>{e.text}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </section>
        </div>
      )}
    </div>
  );
}
