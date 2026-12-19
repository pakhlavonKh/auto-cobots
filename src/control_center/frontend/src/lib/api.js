// REST client for the Control Center backend (#53/#54). Same origin by default: the
// backend serves the built UI, and `npm run dev` proxies /api to 127.0.0.1:8000.

const TOKEN_KEY = 'autocobots_api_token';

export function getToken() {
  try {
    return sessionStorage.getItem(TOKEN_KEY) || '';
  } catch {
    return '';
  }
}

export function setToken(token) {
  try {
    if (token) sessionStorage.setItem(TOKEN_KEY, token);
    else sessionStorage.removeItem(TOKEN_KEY);
  } catch {
    /* storage unavailable: token lives only for this call */
  }
}

export class ApiError extends Error {
  constructor(status, message) {
    super(message);
    this.status = status;
  }
}

export async function api(path, { method = 'GET', body, auth = false, base = '' } = {}) {
  const headers = {};
  if (body !== undefined) headers['Content-Type'] = 'application/json';
  const token = getToken();
  if (auth && token) headers.Authorization = `Bearer ${token}`;
  const res = await fetch(base + path, {
    method,
    headers,
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  let data = null;
  try {
    data = await res.json();
  } catch {
    data = null;
  }
  if (!res.ok) throw new ApiError(res.status, data?.detail || `${res.status} ${res.statusText}`);
  return data;
}

// Split an NDJSON byte stream into parsed objects; tolerant of chunk boundaries.
export function ndjsonParser(onEvent) {
  let buf = '';
  return {
    push(text) {
      buf += text;
      let nl = buf.indexOf('\n');
      while (nl >= 0) {
        const line = buf.slice(0, nl).trim();
        buf = buf.slice(nl + 1);
        if (line) onEvent(JSON.parse(line));
        nl = buf.indexOf('\n');
      }
    },
    end() {
      const line = buf.trim();
      buf = '';
      if (line) onEvent(JSON.parse(line));
    },
  };
}

export async function fetchReplay(runId, { base = '', kinds } = {}) {
  const q = kinds ? `?kinds=${kinds.join(',')}` : '';
  const res = await fetch(`${base}/api/runs/${runId}/replay${q}`);
  if (!res.ok) throw new ApiError(res.status, `replay failed: ${res.status}`);
  const events = [];
  const p = ndjsonParser((e) => events.push(e));
  p.push(await res.text());
  p.end();
  return events;
}

// Index replay events for scrubbing: last pose/humans at or before t, explanations so far.
export function buildTimeline(events) {
  const poses = events.filter((e) => e.type === 'pose');
  const humans = events.filter((e) => e.type === 'humans');
  const explanations = events.filter((e) => e.type === 'explanation');
  const risk = events.filter((e) => e.type === 'risk');
  const ts = events.map((e) => e.t);
  const t0 = ts.length ? Math.min(...ts) : 0;
  const t1 = ts.length ? Math.max(...ts) : 0;
  const lastAt = (arr, t) => {
    let lo = 0;
    let hi = arr.length - 1;
    let best = null;
    while (lo <= hi) {
      const mid = (lo + hi) >> 1;
      if (arr[mid].t <= t) {
        best = arr[mid];
        lo = mid + 1;
      } else hi = mid - 1;
    }
    return best;
  };
  return {
    t0,
    t1,
    poses,
    explanations,
    hasRisk: risk.length > 0,
    at(t) {
      return {
        pose: lastAt(poses, t),
        humans: lastAt(humans, t),
        risk: lastAt(risk, t),
        explanations: explanations.filter((e) => e.t <= t),
      };
    },
  };
}
