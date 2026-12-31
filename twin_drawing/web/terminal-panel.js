// 두 화면(팔 두 개 index.html, 펜 드로잉 drawing.html) 공용 터미널·실기 런처 & E-Stop 모듈
export const STUDIO_HEADERS = { 'Content-Type': 'application/json', 'X-OMX-Twin': '1' };

export async function studioGet(path) {
  const res = await fetch(path, { cache: 'no-store' });
  if (!res.ok) throw new Error(`HTTP ${res.status}`);
  return res.json();
}

export async function studioPost(path, body = {}) {
  const res = await fetch(path, { method: 'POST', headers: STUDIO_HEADERS, body: JSON.stringify(body) });
  const data = await res.json().catch(() => ({ ok: res.ok, message: `HTTP ${res.status}` }));
  if (!res.ok && data.ok !== false) data.ok = false;
  return data;
}

const TERMINAL_HTML = `
  <section class="studio-sec">
    <header><h2>컨테이너 &amp; 실시간 동기화</h2><small>Docker</small></header>
    <div id="t-container-chips" class="chip-row"></div>
    <label class="live"><input type="checkbox" id="t-bridge" checked> ROS 2 <code>/joint_states</code> 실시간 동기화 <output id="t-bridge-state">확인 중</output></label>
    <div class="btn-grid-2">
      <button type="button" data-docker="all" class="btn-accent">컨테이너 3개 시작</button>
      <button type="button" data-docker="xhost">xhost 허용</button>
      <button type="button" data-term="twin_run">트윈 run.sh</button>
      <button type="button" data-term="twin_ros" data-warn="실제 OMX-F에 힘이 들어갑니다. 주변을 비우고 진행하시겠습니까?">트윈 run_ros.sh</button>
      <button type="button" data-quick="usb">팔 USB 확인</button>
      <button type="button" data-quick="cameras">카메라 번호 확인</button>
    </div>
  </section>

  <section class="studio-sec">
    <header><h2 class="h-safe">모터 PID 버전 전환</h2><small id="t-pid-badge">확인 중</small></header>
    <div class="btn-grid-2">
      <button type="button" data-quick="pid_stock" id="btn-pid-stock">초기 순정 PID<br><small>P1000 · I1000 · D1200</small></button>
      <button type="button" data-quick="pid_tuned" id="btn-pid-tuned">흔들림 개선 PID<br><small>P950 · I220 · D420</small></button>
    </div>
  </section>

  <section class="studio-sec">
    <header><h2 class="h-amber">리더 + 팔로워 동시 실행</h2><small>omx_ai</small></header>
    <div class="btn-grid-2">
      <button type="button" data-term="t1_both" class="btn-accent" data-warn="OMX 리더와 팔로워를 함께 실행합니다. 실제 팔이 움직일 수 있으니 주변을 확인하세요.">리더+팔로워 같이 켜기</button>
      <button type="button" data-term="preset_both_arm" data-warn="통신(zenohd)과 리더+팔로워(omx_ai)를 순서대로 실행합니다. 계속하시겠습니까?">통신 + 리더·팔로워</button>
    </div>
  </section>

  <section class="studio-sec">
    <header><h2>드로잉 시뮬레이션</h2><small>T0–T4 · Terminator</small></header>
    <div class="chk-row">
      <label><input type="checkbox" id="t-mock" checked> 시뮬레이션(Mock)</label>
      <label><input type="checkbox" id="t-rust-ctrl" checked> Rust 실시간 제어 (MPC·스플라인·소프트게인)</label>
      <label><input type="checkbox" id="t-rviz"> RViz도 같이 열기</label>
      <label><input type="checkbox" id="t-img-mode"> T3 이미지 인식 포함</label>
    </div>
    <div class="btn-grid-2">
      <button type="button" data-term="t0">T0. Zenoh 라우터</button>
      <button type="button" data-term="t1">T1. OMX 팔로워</button>
      <button type="button" data-term="t2">T2. Cyclo Control</button>
      <button type="button" data-term="t3">T3. 드로잉 컨트롤러</button>
      <button type="button" data-term="t4">T4. RViz 3D 마커</button>
      <button type="button" data-term="t3_bench">Rust 벤치마크 (250/500Hz)</button>
      <button type="button" data-term="shell">빈 컨테이너 쉘</button>
    </div>
    <button type="button" data-term="preset_drawing_all" class="btn-accent full" style="margin-top:6px;">순서대로 전체 실행 (0 → 1 → 2 → 3)</button>
  </section>

  <section class="studio-sec">
    <header><h2 class="h-amber">실기 AI / Cyclo / 자세 제어</h2><small>0–5</small></header>
    <div class="btn-grid-2" style="margin-bottom:6px;">
      <button type="button" data-term="preset_ai_teleop" data-warn="리더로 조종 (1, 2-A)을 실행합니다. 팔이 움직입니다!">시나리오: 조종 (1·2A)</button>
      <button type="button" data-term="preset_ai_record" data-warn="녹화 (1, 2-A, 3, 4)를 실행합니다. 팔이 움직입니다!">시나리오: 녹화</button>
      <button type="button" data-term="preset_ai_test" data-warn="모델 테스트 (1, 2-B, 3, 4)를 실행합니다. 팔이 움직입니다!">시나리오: 모델 테스트</button>
      <button type="button" data-term="preset_ai_cmd" data-warn="명령 제어 (1, 2-B, 5)를 실행합니다. 팔이 움직입니다!">시나리오: 명령 제어</button>
    </div>
    <div class="cam-row">
      <label for="t-video-dev">카메라:</label>
      <input id="t-video-dev" type="text" value="/dev/video1">
      <button type="button" data-term="ai_t3">3. 카메라 열기</button>
    </div>
    <div class="btn-grid-2">
      <button type="button" data-term="ai_t1">1. 통신 (zenohd)</button>
      <button type="button" data-term="ai_t2a" data-warn="터미널 2-A (omx_ai) 실행 시 실제 팔이 움직입니다!">2-A. 리더+팔로워</button>
      <button type="button" data-term="ai_t2b" data-warn="터미널 2-B (omx_f_follower_ai) 실행 시 실제 팔이 움직입니다!">2-B. 팔로워 AI</button>
      <button type="button" data-term="ai_t4">4. Cyclo 열기</button>
      <button type="button" data-term="open_cyclo_web">Cyclo 웹 (:7080)</button>
      <button type="button" data-term="ai_t5">5. 명령어 쉘</button>
    </div>
    <div class="btn-grid-3" style="margin-top:6px;">
      <button type="button" data-quick="joint_states">각도 읽기</button>
      <button type="button" data-quick="origin" data-warn="로봇 팔이 원점(0°)으로 이동합니다(5초). 계속할까요?">원점 이동 (0°)</button>
      <button type="button" data-quick="draw_home" data-warn="로봇 팔이 드로잉 홈 자세로 이동합니다(4초). 계속할까요?">드로잉 홈</button>
      <button type="button" data-quick="folded" data-warn="실제 팔이 접힌 자세로 이동합니다(6초). 계속할까요?">접힌 자세</button>
      <button type="button" data-quick="lecture_home" data-warn="실제 팔이 강의 기본 자세로 이동합니다(6초). 계속할까요?">기본 자세</button>
      <button type="button" data-quick="grip_open" data-warn="집게를 엽니다(0.6). 계속할까요?">집게 열기</button>
      <button type="button" data-quick="grip_close" data-warn="집게를 닫습니다(0.1). 계속할까요?">집게 닫기</button>
    </div>
  </section>

  <section class="studio-sec">
    <header><h2>실행 로그</h2><small>끄기: 팔 받치고 T2 Ctrl+C</small></header>
    <div id="t-logs" class="logbox"></div>
  </section>
`;

export function mountTerminalPanel({
  containerEl,
  estopBtnEl,
  resumeBtnEl,
  toastEl,
  getDrawingHeight = () => 0.025,
  getActiveColor = () => 'cyan',
}) {
  containerEl.innerHTML = TERMINAL_HTML;
  const q = (s) => containerEl.querySelector(s);

  let selectedContainer = 'open_manipulator';
  const mockChk = q('#t-mock');
  const rustCtrlChk = q('#t-rust-ctrl');
  const rvizChk = q('#t-rviz');
  const imgModeChk = q('#t-img-mode');
  const videoDev = q('#t-video-dev');
  const bridgeChk = q('#t-bridge');
  const bridgeState = q('#t-bridge-state');
  const chips = q('#t-container-chips');
  const logBox = q('#t-logs');
  const pidBadge = q('#t-pid-badge');
  const btnPidStock = q('#btn-pid-stock');
  const btnPidTuned = q('#btn-pid-tuned');

  function showToast(msg, isError = false) {
    if (!toastEl) return;
    toastEl.textContent = msg;
    toastEl.classList.toggle('bad', isError);
  }

  function applyStatus(st) {
    if (!st) return;
    selectedContainer = st.default_container || 'open_manipulator';
    const running = new Set(st.containers || []);
    const known = ['open_manipulator', 'cyclo_intelligence', 'lerobot_server'];
    chips.innerHTML = known.map((name) => {
      const on = running.has(name);
      return `<span class="chip"><span class="dot ${on ? '' : 'off'}"></span>${name}</span>`;
    }).join('');

    if (st.pid_profile && pidBadge) {
      const isStock = st.pid_profile === 'stock';
      const isTuned = st.pid_profile === 'tuned';
      pidBadge.textContent = isStock ? '현재: 초기 순정' : isTuned ? '현재: 개선 PID' : '확인 불가';
      btnPidStock?.classList.toggle('active', isStock);
      btnPidTuned?.classList.toggle('active', isTuned);
    }

    if (st.bridge) {
      bridgeChk.checked = !!st.bridge.enabled;
      bridgeState.textContent = st.bridge.enabled
        ? `${st.bridge.status} · ${st.bridge.hz}Hz`
        : '꺼짐';
    }

    if (st.logs && logBox) {
      logBox.innerHTML = st.logs.slice(-14).map((l) => {
        const cls = l.level === 'ok' ? 'ok' : l.level === 'err' ? 'bad' : l.level === 'warn' ? 'warn' : '';
        const safe = String(l.msg).replace(/[&<>]/g, (ch) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;' }[ch]));
        return `<div class="${cls}">[${l.t}] ${safe}</div>`;
      }).join('');
      logBox.scrollTop = logBox.scrollHeight;
    }
  }

  async function refreshStatus() {
    try {
      applyStatus(await studioGet('/api/studio/status'));
    } catch {
      /* standalone file mode */
    }
  }

  async function launchTerm(action, confirmMsg = null) {
    if (confirmMsg && !window.confirm(confirmMsg)) return;
    const res = await studioPost('/api/studio/terminal', {
      action,
      container: selectedContainer,
      mock: mockChk.checked,
      use_rust_ctrl: rustCtrlChk.checked,
      control_hz: 250,
      start_rviz: rvizChk.checked,
      marker: true,
      image_mode: imgModeChk.checked,
      drawing_height: getDrawingHeight(),
      video_device: videoDev.value.trim() || '/dev/video1',
      color: getActiveColor(),
    });
    showToast(res.message || '실행 요청 완료', !res.ok);
    setTimeout(refreshStatus, 500);
  }

  containerEl.querySelectorAll('[data-term]').forEach((btn) => {
    btn.addEventListener('click', () => launchTerm(btn.dataset.term, btn.dataset.warn || null));
  });

  containerEl.querySelectorAll('[data-docker]').forEach((btn) => {
    btn.addEventListener('click', async () => {
      showToast('Docker 명령 실행 중…');
      const res = await studioPost('/api/studio/docker_start', { mode: btn.dataset.docker });
      showToast(res.message || '완료', !res.ok);
      refreshStatus();
    });
  });

  containerEl.querySelectorAll('[data-quick]').forEach((btn) => {
    btn.addEventListener('click', async () => {
      if (btn.dataset.warn && !window.confirm(btn.dataset.warn)) return;
      const res = await studioPost('/api/studio/quick_action', { action: btn.dataset.quick });
      showToast(res.message || '완료', !res.ok);
      setTimeout(refreshStatus, 400);
    });
  });

  bridgeChk.addEventListener('change', async () => {
    const res = await studioPost('/api/studio/bridge', {
      enabled: bridgeChk.checked,
      container: selectedContainer,
    });
    if (res.status) applyStatus(res.status);
  });

  if (estopBtnEl) {
    estopBtnEl.addEventListener('click', async () => {
      const res = await studioPost('/api/studio/estop', { container: selectedContainer });
      showToast(res.message || 'E-Stop 전송됨', !res.ok);
      refreshStatus();
    });
  }

  if (resumeBtnEl) {
    resumeBtnEl.addEventListener('click', async () => {
      showToast('드로잉 컨트롤러(T3) 재가동 중…');
      const res = await studioPost('/api/studio/resume', {
        container: selectedContainer,
        drawing_height: getDrawingHeight(),
        use_rust_ctrl: rustCtrlChk.checked,
        mock: mockChk.checked,
        control_hz: 250,
      });
      showToast(res.message || '재가동 완료', !res.ok);
      setTimeout(refreshStatus, 500);
    });
  }

  refreshStatus();
  setInterval(refreshStatus, 2500);

  return {
    refreshStatus,
    showToast,
    getSelectedContainer: () => selectedContainer,
  };
}
