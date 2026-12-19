import {
  SAFETY_STATE_SEVERITY, actionName, actionSeverity, fmt, fmtTime, riskLevel, role,
} from '../lib/labels.js';

// live messages carry ROS time (wall clock, or sim time when use_sim_time is set)
const clock = (t) => {
  if (t == null) return '';
  if (t > 1e9) return new Date(t * 1000).toLocaleTimeString();
  return fmtTime(0, t);
};

export function RiskGauge({ risk }) {
  const lvl = riskLevel(risk?.level ?? 0);
  const score = risk?.risk_score ?? risk?.score ?? 0;
  const ttc = risk?.time_to_collision_s ?? risk?.ttc_s;
  return (
    <section className="card" aria-label="Collision risk">
      <h3>Collision risk</h3>
      <div className="gauge"><div className="gauge-fill"
        style={{ width: `${Math.round(100 * score)}%`, background: lvl.color }} /></div>
      <div className="kv">
        <span>Level</span><b style={{ color: lvl.color }}>{risk ? lvl.name : '–'}</b>
        <span>Score</span><b>{risk ? fmt(score, 2) : '–'}</b>
        <span>Closest person</span><b>{fmt(risk?.min_distance_m, 2, ' m')}</b>
        <span>Time to collision</span><b>{ttc != null && ttc >= 0 ? fmt(ttc, 1, ' s') : '–'}</b>
      </div>
    </section>
  );
}

export function SafetyStatus({ safetyState, profile, speedLimit, humanAware }) {
  const sev = SAFETY_STATE_SEVERITY[safetyState?.state] || 'muted';
  const limit = speedLimit?.speed_limit;
  return (
    <section className="card" aria-label="Safety status">
      <h3>Safety</h3>
      <div className={`badge ${sev}`} data-testid="safety-state">{safetyState?.state || 'no data'}</div>
      {safetyState?.reasons?.length > 0 && <p className="muted small">{safetyState.reasons.join(', ')}</p>}
      <div className="kv">
        <span>Profile</span><b>{profile?.active_profile || '–'}</b>
        <span>Speed limit</span><b>{limit ? fmt(limit, 2, ' m/s') : 'none'}</b>
        {humanAware && (<><span>Navigation</span>
          <b>{humanAware.action}{humanAware.track != null ? ` (#${humanAware.track})` : ''}</b></>)}
      </div>
    </section>
  );
}

export function ExplanationFeed({ items, t0, title = 'Safety decisions' }) {
  return (
    <section className="card feed" aria-label={title}>
      <h3>{title}</h3>
      {items.length === 0 && <p className="muted">No decisions yet.</p>}
      <ul>
        {items.map((e, i) => {
          const t = e.t ?? (e.header ? e.header.stamp.sec + e.header.stamp.nanosec * 1e-9 : null);
          return (
            <li key={`${t}-${i}`} className={actionSeverity(e.action)}>
              <span className="tag">{actionName(e.action)}</span>
              <span className="code">{e.reason_code}</span>
              <span className="time">{t0 != null ? fmtTime(t0, t) : clock(t)}</span>
              <div>{e.text}</div>
            </li>
          );
        })}
      </ul>
    </section>
  );
}

export function PeopleList({ people }) {
  return (
    <section className="card" aria-label="People">
      <h3>People ({people.length})</h3>
      <ul className="people">
        {people.map((p) => (
          <li key={p.id}><i style={{ background: role(p.role).color }} />#{p.id} {role(p.role).name}
            <span className="muted"> {fmt(Math.hypot(p.vx, p.vy), 1, ' m/s')}</span></li>
        ))}
      </ul>
    </section>
  );
}

export function Legend() {
  return (
    <div className="legend">
      {[0, 1, 2, 3].map((r) => (
        <span key={r}><i style={{ background: role(r).color }} />{role(r).name}</span>
      ))}
      <span><i style={{ background: '#27ae60' }} />Robot</span>
      <span><i className="dash" />Plan / trail</span>
    </div>
  );
}
