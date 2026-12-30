// REST + SSE client for OMX Dr.Dart-Platform Teach Pendant

const HEADERS = {
  'Content-Type': 'application/json',
  'X-OMX-Pendant': '1',
};

async function postJson(url, body = {}) {
  const res = await fetch(url, {
    method: 'POST',
    headers: HEADERS,
    body: JSON.stringify(body),
  });
  let data = null;
  try {
    data = await res.json();
  } catch {
    data = { ok: false, message: `HTTP ${res.status}` };
  }
  return data;
}

export const api = {
  getState: () => fetch('/api/state').then((r) => r.json()),
  power: (action, value) => postJson('/api/control/power', { action, value }),
  jogStart: (kind, axis, direction, ref_frame) => postJson('/api/jog/start', { kind, axis, direction, ref_frame }),
  jogHeartbeat: () => postJson('/api/jog/heartbeat', {}),
  jogStop: (reason = '') => postJson('/api/jog/stop', { reason }),
  jogStep: (kind, axis, direction, step, ref_frame) => postJson('/api/jog/step', { kind, axis, direction, step, ref_frame }),
  movePose: (payload) => postJson('/api/motion/move_pose', payload),
  haltMotion: (action) => postJson('/api/motion/halt', { action }),
  io: (action, payload = {}) => postJson('/api/io', { action, ...payload }),
  vision: (action, payload = {}) => postJson('/api/vision', { action, ...payload }),
  policy: (action, payload = {}) => postJson('/api/policy', { action, ...payload }),
  bringup: (action, payload = {}) => postJson('/api/bringup', { action, ...payload }),
  poses: (payload) => postJson('/api/poses', payload),
  workcell: (payload) => postJson('/api/workcell', payload),
  program: (action, payload = {}) => postJson('/api/program', { action, ...payload }),

  subscribeEvents(onState, onStatus) {
    let es = null;
    let closed = false;
    const connect = () => {
      if (closed) return;
      es = new EventSource('/api/events');
      es.onopen = () => onStatus?.(true);
      es.onmessage = (ev) => {
        try {
          onState(JSON.parse(ev.data));
        } catch {
          // ignore malformed event
        }
      };
      es.onerror = () => {
        onStatus?.(false);
        es?.close();
        if (!closed) setTimeout(connect, 1200);
      };
    };
    connect();
    return () => {
      closed = true;
      es?.close();
    };
  },
};
