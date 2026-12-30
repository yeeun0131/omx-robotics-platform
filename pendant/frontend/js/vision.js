// Vision Studio (Phase 4) — live camera, Pass/Fail inspection, 4-point calibration wizard, virtual scene.

const W = 640;
const H = 480;

export function createVision({ api, numpad, showToast, getSnap, isActive }) {
  const $ = (s) => document.querySelector(s);
  const st = {
    sub: 'inspect',
    job: 'job_top',
    polModel: 'act_stack_box_v2',
    polCkpt: '060000',
    polDur: 40,
    vlmModel: '',
    vlmPrompt: '작업대 위에 어떤 부품들이 있고, 결함이 있는 부품이 있는지 알려줘.',
    vlmBusy: false,
    inspectBusy: false,
    pickRow: -1, // calibration row waiting for an image click
    moveId: -1, // virtual part waiting for an image click
    draft: Array.from({ length: 4 }, () => ({ px: null, rb: null })),
  };
  const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
  let lastKey = '';
  let loopOn = false;
  const img = $('#vzImg');
  const svg = $('#vzSvg');

  // ---------- live frame loop ----------
  function loop() {
    if (!isActive()) { loopOn = false; return; }
    img.onload = () => { $('#vzNoCam').classList.add('hidden'); setTimeout(loop, 110); };
    img.onerror = () => { $('#vzNoCam').classList.remove('hidden'); setTimeout(loop, 900); };
    img.src = `/api/vision/frame.jpg?ts=${Date.now()}`;
  }
  function ensureLoop() {
    if (isActive() && !loopOn) { loopOn = true; loop(); }
  }

  // ---------- overlay ----------
  function drawOverlay(v) {
    let s = '';
    const calib = v.calib;
    if (calib && calib.src) {
      calib.src.forEach((p, i) => { s += `<circle cx="${p[0]}" cy="${p[1]}" r="6" class="vz-calpt"/><text x="${p[0] + 9}" y="${p[1] - 7}" class="vz-lbl dim">C${i + 1}</text>`; });
    }
    st.draft.forEach((d, i) => {
      if (d.px) s += `<g><line x1="${d.px[0] - 10}" y1="${d.px[1]}" x2="${d.px[0] + 10}" y2="${d.px[1]}" class="vz-cross"/><line x1="${d.px[0]}" y1="${d.px[1] - 10}" x2="${d.px[0]}" y2="${d.px[1] + 10}" class="vz-cross"/><text x="${d.px[0] + 12}" y="${d.px[1] - 8}" class="vz-lbl cyan">P${i + 1}</text></g>`;
    });
    (v.objects || []).forEach((o, i) => {
      const cls = o.pass ? 'ok' : 'ng';
      const tag = o.label ? `${o.label} ${Math.round((o.conf || 0) * 100)}% ` : '';
      if (o.bbox) {
        const [x1, y1, x2, y2] = o.bbox;
        s += `<rect x="${x1}" y="${y1}" width="${x2 - x1}" height="${y2 - y1}" class="vz-box ${cls} ${o.selected ? 'sel' : ''}"/>`;
        s += `<circle cx="${o.u}" cy="${o.v}" r="4" class="vz-dot ${cls}"/>`;
        s += `<text x="${x1 + 4}" y="${Math.max(16, y1 - 6)}" class="vz-lbl ${cls}">#${i + 1} ${tag}${o.pass ? 'PASS' : 'FAIL'}${o.x !== undefined ? ` (${o.x}, ${o.y})` : ''}</text>`;
      } else {
        const a = (o.angle_deg * Math.PI) / 180;
        const hw = o.major_px / 2; const hh = o.minor_px / 2;
        const pts = [[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]].map(([x, y]) => `${(o.u + x * Math.cos(a) - y * Math.sin(a)).toFixed(1)},${(o.v + x * Math.sin(a) + y * Math.cos(a)).toFixed(1)}`).join(' ');
        s += `<polygon points="${pts}" class="vz-box ${cls} ${o.selected ? 'sel' : ''}"/><circle cx="${o.u}" cy="${o.v}" r="4" class="vz-dot ${cls}"/>`;
        s += `<text x="${o.u + 8}" y="${o.v - hh - 8}" class="vz-lbl ${cls}">#${i + 1} ${tag}${o.pass ? 'PASS' : 'FAIL'}${o.x !== undefined ? ` (${o.x}, ${o.y})` : ''}</text>`;
      }
    });
    svg.innerHTML = s;
  }

  // ---------- panes ----------
  const btn = (id, label, cls = 'btn-outline') => `<button id="${id}" type="button" class="${cls}">${label}</button>`;
  const num = (id, val, unit = '') => `<button id="${id}" type="button" class="prop-num-btn mono">${val}${unit} ⌨</button>`;
  const sel = (id, opts, cur) => `<select id="${id}">${opts.map((o) => `<option value="${o}" ${o === cur ? 'selected' : ''}>${o}</option>`).join('')}</select>`;

  function inspectPane(v) {
    const job = v.jobs[st.job] || Object.values(v.jobs)[0] || {};
    const det = job.detector || 'color';
    const isYolo = det === 'yolo';
    const isVlm = det === 'vlm';
    const vlm = v.vlm || { online: false, models: [], default_model: 'qwen3.5:9b' };
    const r = v.result;
    let res = '<div class="muted small">아직 검사 결과가 없습니다. ▶ Inspect 를 눌러보세요.</div>';
    if (r) {
      const clsInfo = r.label ? `<span>class</span><b>${esc(r.label)} (${Math.round((r.conf || 0) * 100)}%)</b>` : '';
      const vlmSum = r.vlm_summary ? `<div class="small" style="margin-top:5px;"><b>VLM (${esc(r.vlm_model || '')}${r.vlm_elapsed_s ? `, ${r.vlm_elapsed_s}s` : ''}):</b> ${esc(r.vlm_summary)}</div>` : '';
      res = `<div class="vz-verdict ${r.passed ? 'ok' : 'ng'}">${r.count === 0 ? 'NO PART' : (r.passed ? 'PASS' : 'FAIL')}</div>
        <div class="vz-kv mono"><span>job</span><b>${esc(r.job)}</b><span>검출</span><b>${r.count} (P${r.n_pass}/F${r.n_fail})</b>${clsInfo}
        <span>pixel</span><b>${r.u ?? '–'}, ${r.v ?? '–'} / ${r.angle ?? '–'}°</b>
        <span>robot</span><b>${r.posx ? `X${r.x} Y${r.y} Z${r.z} R${r.roll}` : (r.calibrated ? '–' : '캘리브레이션 필요')}</b></div>
        ${vlmSum}
        ${r.reasons?.length ? `<div class="vz-reasons">${r.reasons.map((x) => `<div>• ${esc(x)}</div>`).join('')}</div>` : ''}
        <div class="muted small">프로그램에서: <code>vision["passed"]</code>, <code>vision["posx"]</code>, <code>vision["posx_above"]</code></div>`;
    }
    const modelOpts = (v.models && v.models.length)
      ? v.models.map((m) => `<option value="${esc(m)}" ${m === job.model ? 'selected' : ''}>${esc(m)}</option>`).join('')
      : '<option value="">(.onnx 파일 없음)</option>';
    const vlmList = vlm.models?.length ? vlm.models : [job.vlm_model || vlm.default_model || 'qwen3.5:9b'];
    const curVlmJobModel = job.vlm_model || vlm.default_model || vlmList[0];
    const vlmModelOpts = vlmList.map((m) => `<option value="${esc(m)}" ${m === curVlmJobModel ? 'selected' : ''}>${esc(m)}</option>`).join('');
    const detFields = isVlm
      ? `<div class="vz-calstat ${vlm.online ? 'ok' : 'ng'}">${vlm.online ? `✔ Ollama 연결됨 (${esc(vlm.host || '')})` : `⚠ Ollama 오프라인 — ~/.local/bin/ollama serve 필요`}</div>
        <div class="prop-row"><span>VLM 모델</span><select id="vzVlmJobModel">${vlmModelOpts}</select></div>
        <div class="small muted" style="margin-top:4px;">검사 프롬프트 (PASS/FAIL + 위치)</div>
        <textarea id="vzVlmJobPrompt" class="vz-textarea" rows="3">${esc(job.prompt || '')}</textarea>`
      : isYolo
      ? `<div class="vz-calstat ${v.onnx_ready ? 'ok' : 'ng'}">${v.onnx_ready ? '✔' : '⚠'} ${esc(v.onnx_msg || 'ONNX 상태')}</div>
        <div class="prop-row"><span>ONNX 모델</span><select id="vzModel">${modelOpts}</select></div>
        <div class="prop-row"><span>신뢰도 ≥</span>${num('vzConf', job.conf ?? 0.45)}</div>
        <div class="prop-row"><span>PASS 클래스</span><input id="vzPassCls" value="${esc(job.pass_classes ?? 'good')}" placeholder="good (쉼표 구분)" /></div>
        <div class="prop-row"><span>FAIL 클래스</span><input id="vzFailCls" value="${esc(job.fail_classes ?? 'defect')}" placeholder="defect (쉼표 구분)" /></div>
        <div class="muted small">모델 폴더: <code>omx_pendant/models/*.onnx</code></div>`
      : `<div class="prop-row"><span>색상</span>${sel('vzColor', v.colors, job.color || 'any')}</div>
        <div class="prop-row"><span>면적 최소 (px²)</span>${num('vzAmin', job.area_min ?? 1500)}</div>
        <div class="prop-row"><span>면적 최대 (px²)</span>${num('vzAmax', job.area_max ?? 9000)}</div>
        <div class="prop-row"><span>형상 충실도 ≥</span>${num('vzFill', job.min_fill ?? 0.95)}</div>`;

    const snap = getSnap();
    const pol = snap?.policy || {};
    const pModels = pol.models || [];
    if (pModels.length && !pModels.some((m) => m.name === st.polModel)) {
      st.polModel = pModels[0].name;
      st.polCkpt = pModels[0].latest;
    }
    const curPolObj = pModels.find((m) => m.name === st.polModel);
    const pCkpts = curPolObj?.checkpoints?.length ? curPolObj.checkpoints : ['060000', '040000', '020000'];
    if (!pCkpts.includes(st.polCkpt)) st.polCkpt = pCkpts[0];
    const polRunning = pol.state === 'RUNNING' || pol.state === 'LOADING';
    const polStatusTxt = polRunning
      ? `실행 중 (${pol.remaining_s ?? 0}s 남음)`
      : (pol.cyclo?.online ? `Cyclo 연결됨 (${pol.cyclo.orchestrator})` : 'Cyclo 오프라인 (Virtual 가능)');

    return `<div class="prop-row"><span>Job</span>${sel('vzJob', Object.keys(v.jobs), st.job)}</div>
      <div class="row-gap">${btn('vzInspectBtn', st.inspectBusy ? '⏳ 추론 중...' : '▶ Inspect', 'btn-primary flex-1')}</div>
      <div class="vz-result">${res}</div>
      <div class="vz-params">
        <div class="row-gap" style="justify-content:space-between;margin-bottom:6px;">
          <strong class="small">🤖 ACT 모방학습 Pick &amp; Place</strong>
          <span class="mono small ${polRunning ? 'ok' : 'muted'}">${polStatusTxt}</span>
        </div>
        <div class="prop-row"><span>모델</span>${sel('vzPolModel', pModels.length ? pModels.map((m) => m.name) : ['act_stack_box_v2'], st.polModel)}</div>
        <div class="prop-row"><span>체크포인트</span>${sel('vzPolCkpt', pCkpts, st.polCkpt)}</div>
        <div class="row-gap" style="margin-top:6px;">
          ${btn('vzPolStart', polRunning ? '실행 중...' : '▶ ACT 실행', 'btn-primary small flex-1')}
          ${btn('vzPolStop', '■ 정지', 'btn-outline small danger')}
        </div>
      </div>
      <div class="vz-params">
        <div class="row-gap" style="justify-content:space-between;margin-bottom:6px;">
          <strong class="small">📸 YOLO 학습용 사진 저장</strong>
          <span class="mono small muted">저장됨: ${v.dataset_count ?? 0}장</span>
        </div>
        <div class="row-gap">
          ${btn('vzCapGood', '📸 양품(good)', 'btn-outline small flex-1')}
          ${btn('vzCapFail', '📸 불량(defect)', 'btn-outline small flex-1')}
        </div>
      </div>
      <details class="vz-params" ${isYolo || isVlm ? 'open' : ''}><summary>Job 파라미터 (${isVlm ? 'VLM' : isYolo ? 'YOLO' : 'Color'})</summary>
        <div class="prop-row"><span>검출기</span><select id="vzDet"><option value="color" ${det === 'color' ? 'selected' : ''}>Color (색상 규칙)</option><option value="yolo" ${isYolo ? 'selected' : ''}>YOLO (ONNX 모델)</option><option value="vlm" ${isVlm ? 'selected' : ''}>VLM (Ollama 로컬)</option></select></div>
        ${detFields}
        <div class="prop-row"><span>선택 기준</span>${sel('vzSelect', v.selectors, job.select || 'largest')}</div>
        <div class="prop-row"><span>파지 Z 오프셋 (mm)</span>${num('vzGz', job.grasp_z_mm ?? 0)}</div>
        <div class="prop-row"><span>접근 높이 (mm)</span>${num('vzApp', job.approach_mm ?? 40)}</div>
        <div class="prop-row"><span>장축에 수직 파지</span><select id="vzAcross"><option value="1" ${job.grip_across ? 'selected' : ''}>예</option><option value="0" ${job.grip_across ? '' : 'selected'}>아니오</option></select></div>
      </details>`;
  }

  function vlmPane(v) {
    const vlm = v.vlm || { online: false, host: 'http://127.0.0.1:11434', models: [], default_model: 'qwen3.5:9b' };
    const models = vlm.models?.length ? vlm.models : [vlm.default_model || 'qwen3.5:9b'];
    if (!st.vlmModel || !models.includes(st.vlmModel)) st.vlmModel = vlm.default_model || models[0];
    const chat = v.vlm_chat;
    const ansHtml = chat
      ? `<div class="vz-vlm-meta mono"><span>${esc(chat.model)}</span><span>${chat.elapsed_s}s</span></div>
         <div class="vz-vlm-ans">${esc(chat.answer)}</div>`
      : '<div class="muted small">현재 카메라 영상에 대해 질문을 입력하고 <b>▶ VLM 질문하기</b>를 눌러보세요.</div>';
    return `<div class="vz-calstat ${vlm.online ? 'ok' : 'ng'}">${vlm.online ? `✔ Ollama 연결됨 (${esc(vlm.host)})` : `⚠ Ollama 오프라인 — 터미널에서 ~/.local/bin/ollama serve 실행`}</div>
      <div class="row-gap">
        <div class="prop-row flex-1" style="margin:0;"><span>모델</span>${sel('vzVlmModel', models, st.vlmModel)}</div>
        ${btn('vzVlmRefresh', '↺', 'btn-outline small')}
      </div>
      <div class="vz-chips">
        <button type="button" class="btn-outline small" data-vlmpreset="작업대 위에 있는 부품들의 색상, 위치, 상태를 간단히 설명해줘.">장면 설명</button>
        <button type="button" class="btn-outline small" data-vlmpreset="작업대 위 부품 중 구멍이나 파손 같은 결함이 있는 부품이 있는지 찾아줘.">결함 찾기</button>
        <button type="button" class="btn-outline small" data-vlmpreset="로봇이 먼저 집어야 할 양품 부품의 위치와 이유를 한 줄로 알려줘.">파지 추천</button>
      </div>
      <textarea id="vzVlmPrompt" class="vz-textarea" rows="3" placeholder="현재 카메라 화면에 대해 질문하세요...">${esc(st.vlmPrompt)}</textarea>
      <div class="row-gap">
        ${btn('vzVlmAsk', st.vlmBusy ? '⏳ 추론 중...' : '▶ VLM 질문하기', 'btn-primary flex-1')}
        ${btn('vzVlmInspect', st.inspectBusy ? '⏳ 검사 중...' : '🎯 VLM 검사', 'btn-outline')}
      </div>
      <div class="vz-params">${ansHtml}</div>
      <div class="muted small">💡 <b>🎯 VLM 검사</b>는 <code>job_vlm</code>으로 PASS/FAIL·좌표를 추출해 화면에 오버레이하고, 티칭펜던트 프로그램(<code>VISION job_vlm</code>)에서도 그대로 사용할 수 있습니다.</div>`;
  }

  function calibPane(v) {
    const c = v.calib;
    const status = c
      ? `<div class="vz-calstat ok">✔ 캘리브레이션 ${c.virtual_default ? '(가상 장면 기본값)' : '완료'} — 평균오차 ${c.rmse_mm} mm · 최대 ${c.max_err_mm} mm · table Z ${c.table_z_mm} mm</div>`
      : '<div class="vz-calstat ng">✖ 캘리브레이션 없음 — 아래 점을 지정하세요.</div>';
    const rows = st.draft.map((d, i) => `<div class="vz-calrow ${st.pickRow === i ? 'picking' : ''}">
        <b>P${i + 1}</b>
        <button data-vzpick="${i}" type="button" class="btn-outline small">${d.px ? `${d.px[0].toFixed(0)}, ${d.px[1].toFixed(0)}` : '이미지 클릭'}</button>
        <button data-vztcp="${i}" type="button" class="btn-outline small">${d.rb ? `${d.rb.x}, ${d.rb.y}, ${d.rb.z}` : 'TCP 읽기'}</button>
        ${st.draft.length > 4 ? `<button data-vzdel="${i}" type="button" class="btn-outline small">✕</button>` : '<span></span>'}
      </div>`).join('');
    return `${status}
      <div class="muted small vz-help">① 작업대에 넓게 퍼진 점 4개(예: A4 용지 모서리)를 표시 ② 각 점에 로봇 TCP를 정확히 맞추고 <b>TCP 읽기</b> ③ <b>이미지 클릭</b> 후 카메라 영상에서 같은 점을 클릭. 점을 더 추가하면 정확도가 올라갑니다.</div>
      <div class="vz-calhead mono"><span></span><span>Pixel (u, v)</span><span>Robot (x, y, z mm)</span><span></span></div>
      ${rows}
      <div class="row-gap">${btn('vzAddPt', '+ 점 추가')}${btn('vzCalc', '계산 · 저장', 'btn-primary flex-1')}${btn('vzCalClear', '삭제')}</div>`;
  }

  function cameraPane(v) {
    if (v.source === 'virtual') {
      return '<div class="muted small vz-help">노출·게인·밝기 설정은 <strong>실물 USB 카메라</strong>(예: <code>/dev/video0</code>)를 상단에서 선택하면 조절할 수 있습니다.</div>';
    }
    const ctrls = v.cam_controls || [];
    if (!ctrls.length) {
      return '<div class="muted small vz-help">이 카메라에서 조회된 하드웨어 제어 항목이 없습니다.</div>';
    }
    const rows = ctrls.map((c) => {
      if (c.kind === 'exp_mode') {
        const isManual = Number(c.value) === 1;
        return `<div class="prop-row"><span>${c.label}</span><select data-camk="${c.key}"><option value="3" ${!isManual ? 'selected' : ''}>자동 (Auto)</option><option value="1" ${isManual ? 'selected' : ''}>수동 고정 (Manual)</option></select></div>`;
      }
      if (c.kind === 'bool') {
        const on = Number(c.value) !== 0;
        return `<div class="prop-row"><span>${c.label}</span><select data-camk="${c.key}"><option value="1" ${on ? 'selected' : ''}>자동 (ON)</option><option value="0" ${!on ? 'selected' : ''}>수동 고정 (OFF)</option></select></div>`;
      }
      return `<div class="vz-ctrl-row">
        <div class="vz-ctrl-head"><span>${c.label}</span><span class="mono" data-camv="${c.key}">${c.value}</span></div>
        <input type="range" data-camr="${c.key}" min="${c.min}" max="${c.max}" step="${c.step}" value="${c.value}" />
      </div>`;
    }).join('');
    return `<div class="muted small vz-help">💡 <strong>노출 시간</strong>을 움직이면 자동으로 수동 노출 모드로 전환되어 로봇 팔이 들어와도 밝기가 흔들리지 않습니다.</div>
      ${rows}
      <div class="row-gap">${btn('vzCamReset', '↺ 기본값 복원', 'btn-outline flex-1')}</div>`;
  }

  function scenePane(v) {
    if (v.source !== 'virtual') return '<div class="muted small">가상 장면은 카메라 소스가 <b>virtual</b> 일 때만 사용됩니다. 실물 카메라는 작업대 위 부품을 직접 움직이세요.</div>';
    const rows = (v.virtual_parts || []).map((p) => `<div class="vz-part"><b>#${p.id}</b><span class="mono">(${Math.round(p.u)}, ${Math.round(p.v)}) ${Math.round(p.angle)}°</span>
        <button data-vzp="defect" data-id="${p.id}" type="button" class="btn-outline small">${p.defect ? '결함 ON' : '결함 OFF'}</button>
        <button data-vzp="rot" data-id="${p.id}" data-d="-15" type="button" class="btn-outline small">↺</button>
        <button data-vzp="rot" data-id="${p.id}" data-d="15" type="button" class="btn-outline small">↻</button>
        <button data-vzp="move" data-id="${p.id}" type="button" class="btn-outline small ${st.moveId === p.id ? 'active-btn' : ''}">이동(클릭)</button>
        <button data-vzp="del" data-id="${p.id}" type="button" class="btn-outline small">✕</button></div>`).join('');
    return `<div class="muted small vz-help">테스트용 가상 작업대입니다. 부품을 옮기고 결함을 켜서 Pass/Fail 및 좌표 변환을 시험하세요.</div>${rows}
      <div class="row-gap">${btn('vzShuffle', '위치 섞기')}${btn('vzReset', '초기화')}</div>`;
  }

  function sourcePane(v) {
    const opts = ['virtual', ...v.devices.map((d) => d.path)];
    const names = Object.fromEntries(v.devices.map((d) => [d.path, d.name]));
    $('#vzSource').innerHTML = opts.map((o) => `<option value="${o}" ${o === v.source ? 'selected' : ''}>${o === 'virtual' ? 'Virtual Scene' : `${o} · ${names[o]}`}</option>`).join('');
    $('#vzRole').value = v.role;
    $('#vzCamState').textContent = v.cam_error ? `⚠ ${v.cam_error}` : '';
  }

  // ---------- render ----------
  function render() {
    const snap = getSnap();
    if (!snap?.vision) return;
    ensureLoop();
    const activeId = document.activeElement?.id;
    if (activeId === 'vzVlmPrompt' || activeId === 'vzVlmJobPrompt') return;
    const v = snap.vision;
    const key = JSON.stringify([v, snap.policy, st.sub, st.job, st.polModel, st.polCkpt, st.vlmModel, st.vlmBusy, st.inspectBusy, st.pickRow, st.moveId, st.draft]);
    if (key === lastKey) return;
    lastKey = key;
    if (!v.jobs[st.job]) st.job = Object.keys(v.jobs)[0];
    sourcePane(v);
    document.querySelectorAll('[data-vzsub]').forEach((b) => b.classList.toggle('active', b.dataset.vzsub === st.sub));
    const pane = { inspect: inspectPane, vlm: vlmPane, calib: calibPane, camera: cameraPane, scene: scenePane }[st.sub](v);
    $('#vzPane').innerHTML = pane;
    const hint = st.pickRow >= 0 ? `P${st.pickRow + 1} 픽셀 지정: 영상에서 클릭하세요` : st.moveId >= 0 ? `부품 #${st.moveId} 이동: 영상에서 클릭하세요` : '';
    $('#vzHint').textContent = hint;
    $('#vzHint').classList.toggle('hidden', !hint);
    bindPane(v);
    drawOverlay(v);
  }

  async function call(action, payload = {}, quiet = false) {
    const r = await api.vision(action, payload);
    if (!quiet || !r.ok) showToast(r.message);
    return r;
  }

  function bindPane(v) {
    const job = v.jobs[st.job] || {};
    const saveJob = (patch) => call('save_job', { name: st.job, job: { ...job, ...patch } }, true);
    $('#vzJob')?.addEventListener('change', (e) => { st.job = e.target.value; lastKey = ''; render(); });
    $('#vzInspectBtn')?.addEventListener('click', async () => {
      if (st.inspectBusy) return;
      st.inspectBusy = true; lastKey = ''; render();
      try { await call('inspect', { job: st.job }); }
      finally { st.inspectBusy = false; lastKey = ''; render(); }
    });
    $('#vzVlmJobModel')?.addEventListener('change', (e) => saveJob({ vlm_model: e.target.value }));
    $('#vzVlmJobPrompt')?.addEventListener('change', (e) => saveJob({ prompt: e.target.value }));
    $('#vzVlmModel')?.addEventListener('change', (e) => { st.vlmModel = e.target.value; lastKey = ''; render(); });
    $('#vzVlmPrompt')?.addEventListener('input', (e) => { st.vlmPrompt = e.target.value; });
    $('#vzVlmRefresh')?.addEventListener('click', () => call('vlm_refresh'));
    document.querySelectorAll('[data-vlmpreset]').forEach((b) => b.addEventListener('click', () => {
      st.vlmPrompt = b.dataset.vlmpreset; lastKey = ''; render();
    }));
    $('#vzVlmAsk')?.addEventListener('click', async () => {
      if (st.vlmBusy) return;
      const prompt = ($('#vzVlmPrompt')?.value ?? st.vlmPrompt).trim();
      if (!prompt) { showToast('프롬프트를 입력하세요.'); return; }
      st.vlmPrompt = prompt;
      st.vlmBusy = true; lastKey = ''; render();
      try { await call('vlm_ask', { prompt, model: st.vlmModel }); }
      finally { st.vlmBusy = false; lastKey = ''; render(); }
    });
    $('#vzVlmInspect')?.addEventListener('click', async () => {
      if (st.inspectBusy) return;
      st.job = 'job_vlm';
      st.inspectBusy = true; lastKey = ''; render();
      try { await call('inspect', { job: 'job_vlm' }); }
      finally { st.inspectBusy = false; lastKey = ''; render(); }
    });
    $('#vzCapGood')?.addEventListener('click', () => call('capture_dataset', { tag: 'good' }));
    $('#vzCapFail')?.addEventListener('click', () => call('capture_dataset', { tag: 'defect' }));
    $('#vzPolModel')?.addEventListener('change', (e) => {
      st.polModel = e.target.value;
      const mObj = (getSnap()?.policy?.models || []).find((m) => m.name === st.polModel);
      if (mObj?.latest) st.polCkpt = mObj.latest;
      lastKey = ''; render();
    });
    $('#vzPolCkpt')?.addEventListener('change', (e) => { st.polCkpt = e.target.value; lastKey = ''; render(); });
    $('#vzPolStart')?.addEventListener('click', async () => {
      const r = await api.policy('start', { model: st.polModel, checkpoint: st.polCkpt, duration_s: st.polDur, publish_to_robot: true });
      showToast(r.message);
    });
    $('#vzPolStop')?.addEventListener('click', async () => {
      const r = await api.policy('stop');
      showToast(r.message);
    });
    $('#vzDet')?.addEventListener('change', (e) => saveJob({ detector: e.target.value }));
    $('#vzModel')?.addEventListener('change', (e) => saveJob({ model: e.target.value }));
    $('#vzPassCls')?.addEventListener('change', (e) => saveJob({ pass_classes: e.target.value }));
    $('#vzFailCls')?.addEventListener('change', (e) => saveJob({ fail_classes: e.target.value }));
    $('#vzColor')?.addEventListener('change', (e) => saveJob({ color: e.target.value }));
    $('#vzSelect')?.addEventListener('change', (e) => saveJob({ select: e.target.value }));
    $('#vzAcross')?.addEventListener('change', (e) => saveJob({ grip_across: e.target.value === '1' }));
    const np = (id, title, key, min, max, dec) => $(id)?.addEventListener('click', () => numpad.open({ title, value: job[key] ?? 0, min, max, decimals: dec, onApply: (val) => saveJob({ [key]: val }) }));
    np('#vzConf', '신뢰도 기준', 'conf', 0.05, 0.99, 2);
    np('#vzAmin', '면적 최소', 'area_min', 0, 300000, 0);
    np('#vzAmax', '면적 최대', 'area_max', 0, 300000, 0);
    np('#vzFill', '형상 충실도', 'min_fill', 0, 1.2, 2);
    np('#vzGz', '파지 Z 오프셋', 'grasp_z_mm', -30, 100, 1);
    np('#vzApp', '접근 높이', 'approach_mm', 5, 150, 0);

    document.querySelectorAll('[data-vzpick]').forEach((b) => b.addEventListener('click', () => { const i = Number(b.dataset.vzpick); st.pickRow = st.pickRow === i ? -1 : i; st.moveId = -1; lastKey = ''; render(); }));
    document.querySelectorAll('[data-vztcp]').forEach((b) => b.addEventListener('click', async () => {
      const r = await call('current_tcp', {}, true);
      if (r.ok) { st.draft[Number(b.dataset.vztcp)].rb = r.result; lastKey = ''; render(); }
    }));
    document.querySelectorAll('[data-vzdel]').forEach((b) => b.addEventListener('click', () => { st.draft.splice(Number(b.dataset.vzdel), 1); lastKey = ''; render(); }));
    $('#vzAddPt')?.addEventListener('click', () => { if (st.draft.length < 8) st.draft.push({ px: null, rb: null }); lastKey = ''; render(); });
    $('#vzCalc')?.addEventListener('click', async () => {
      if (st.draft.some((d) => !d.px || !d.rb)) { showToast('모든 점의 픽셀과 로봇 좌표를 지정하세요.'); return; }
      const r = await call('calibrate', { src: st.draft.map((d) => d.px), dst: st.draft.map((d) => [d.rb.x, d.rb.y, d.rb.z]) });
      if (r.ok) { st.draft = Array.from({ length: 4 }, () => ({ px: null, rb: null })); lastKey = ''; render(); }
    });
    $('#vzCalClear')?.addEventListener('click', () => call('clear_calibration'));

    document.querySelectorAll('[data-vzp]').forEach((b) => b.addEventListener('click', () => {
      const id = Number(b.dataset.id); const part = (v.virtual_parts || []).find((p) => p.id === id);
      const op = b.dataset.vzp;
      if (op === 'defect') call('virtual', { op: 'toggle_defect', id }, true);
      else if (op === 'del') call('virtual', { op: 'remove', id }, true);
      else if (op === 'rot') call('virtual', { op: 'move', id, angle: part.angle + Number(b.dataset.d) }, true);
      else if (op === 'move') { st.moveId = st.moveId === id ? -1 : id; st.pickRow = -1; lastKey = ''; render(); }
    }));
    $('#vzShuffle')?.addEventListener('click', () => call('virtual', { op: 'shuffle' }, true));
    $('#vzReset')?.addEventListener('click', () => call('virtual', { op: 'reset' }, true));

    // Camera V4L2 controls
    document.querySelectorAll('[data-camk]').forEach((el) => el.addEventListener('change', (e) => {
      call('set_cam_ctrl', { key: el.dataset.camk, value: Number(e.target.value) }, true);
    }));
    document.querySelectorAll('[data-camr]').forEach((el) => {
      let timer = null;
      const send = (val) => call('set_cam_ctrl', { key: el.dataset.camr, value: Number(val) }, true);
      el.addEventListener('input', (e) => {
        const lbl = document.querySelector(`[data-camv="${el.dataset.camr}"]`);
        if (lbl) lbl.textContent = e.target.value;
        clearTimeout(timer);
        timer = setTimeout(() => send(e.target.value), 120);
      });
      el.addEventListener('change', (e) => { clearTimeout(timer); send(e.target.value); });
    });
    $('#vzCamReset')?.addEventListener('click', () => call('reset_cam_ctrl'));
  }

  // ---------- static handlers ----------
  document.querySelectorAll('[data-vzsub]').forEach((b) => b.addEventListener('click', () => { st.sub = b.dataset.vzsub; lastKey = ''; render(); }));
  $('#vzRole').addEventListener('change', (e) => call('set_source', { role: e.target.value }, true));
  $('#vzSource').addEventListener('change', (e) => call('set_source', { source: e.target.value }));
  $('#vzStage').addEventListener('click', async (e) => {
    const rect = img.getBoundingClientRect();
    const u = Math.max(0, Math.min(W, ((e.clientX - rect.left) / rect.width) * W));
    const vv = Math.max(0, Math.min(H, ((e.clientY - rect.top) / rect.height) * H));
    if (st.pickRow >= 0) {
      st.draft[st.pickRow].px = [Number(u.toFixed(1)), Number(vv.toFixed(1))];
      st.pickRow = -1; lastKey = ''; render();
    } else if (st.moveId >= 0) {
      const id = st.moveId; st.moveId = -1;
      await call('virtual', { op: 'move', id, u, v: vv }, true);
    }
  });

  return { render };
}
