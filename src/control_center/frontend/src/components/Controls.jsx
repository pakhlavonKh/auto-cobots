import { useEffect, useState } from 'react';

import { api, getToken, setToken } from '../lib/api.js';

// Operator commands through the REST API (#53): pressing the e-stop needs no token,
// release / reset / profile changes do. Every call is audited by the backend.
export default function Controls({ health, profile, onResult }) {
  const [token, setTok] = useState(getToken());
  const [busy, setBusy] = useState('');
  // names in safety_control/behavior_profiles/config/behavior_profiles.yaml
  const [profiles, setProfiles] = useState(['default', 'cautious', 'child_zone']);
  const [choice, setChoice] = useState('');
  const rosOk = !!health?.ros;

  useEffect(() => {
    const roles = profile?.available_profiles || profile?.profiles;
    if (Array.isArray(roles) && roles.length) setProfiles(roles);
    else if (profile?.active_profile) {
      setProfiles((p) => (p.includes(profile.active_profile) ? p : [...p, profile.active_profile]));
    }
  }, [profile]);

  const run = async (label, path, body, auth = true) => {
    setBusy(label);
    try {
      const r = await api(path, { method: 'POST', body, auth });
      onResult?.({ ok: r.ok !== false, text: `${label}: ${r.message}` });
    } catch (e) {
      onResult?.({ ok: false, text: `${label}: ${e.message}` });
    } finally {
      setBusy('');
    }
  };

  const saveToken = (v) => {
    setTok(v);
    setToken(v.trim());
  };

  return (
    <section className="card controls" aria-label="Operator controls">
      <h3>Operator controls</h3>
      {!rosOk && <p className="muted small">Backend not connected to ROS (start it with --ros).</p>}
      <button type="button" className="estop" disabled={!rosOk || busy !== ''}
        onClick={() => run('E-stop', '/api/estop', { pressed: true }, false)}>
        EMERGENCY STOP
      </button>
      <div className="row">
        <button type="button" disabled={!rosOk || !token || busy !== ''}
          onClick={() => run('Release e-stop', '/api/estop', { pressed: false })}>Release e-stop</button>
        <button type="button" disabled={!rosOk || !token || busy !== ''}
          onClick={() => run('Reset', '/api/estop/reset')}>Reset latch</button>
      </div>
      <div className="row">
        <select aria-label="Behaviour profile" value={choice} onChange={(e) => setChoice(e.target.value)}>
          <option value="">Profile…</option>
          {profiles.map((p) => <option key={p} value={p}>{p}</option>)}
        </select>
        <input aria-label="Custom profile" placeholder="or type a name"
          onChange={(e) => setChoice(e.target.value.trim())} />
        <button type="button" disabled={!rosOk || !token || !choice || busy !== ''}
          onClick={() => run('Profile', '/api/profile', { profile: choice })}>Apply</button>
      </div>
      <label className="small">API token
        <input type="password" autoComplete="off" value={token}
          placeholder="AUTOCOBOTS_API_TOKEN" onChange={(e) => saveToken(e.target.value)} />
      </label>
      {!health?.writes_enabled && <p className="muted small">The backend has no token configured: only the e-stop works.</p>}
    </section>
  );
}
