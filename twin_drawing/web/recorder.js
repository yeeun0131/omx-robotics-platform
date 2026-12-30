// 에피소드 녹화·재생: OMX-L(action)과 OMX-F(state)의 관절 각도를 시간과 함께 기록한다.
// 피지컬 AI 모방학습 데이터 수집(LeRobot 방식)을 연습하기 위한 기능이다.
// 녹화는 화면 속 로봇 값을 읽을 뿐이고, 재생은 화면 속 OMX-F만 움직인다. 실물에는 아무것도 보내지 않는다.
const RAD = Math.PI / 180;
const JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'gripper_joint_1'];
const HZ = 30;

export function mountRecorder(twin, container) {
  const el = document.createElement('section');
  el.className = 'recorder';
  el.innerHTML = `<header><h2>에피소드 녹화 <small>데이터 수집 연습</small></h2></header>
    <div class="poses">
      <button data-a="rec">● 녹화 시작</button>
      <button data-a="play" disabled>▶ 재생</button>
      <button data-a="save" disabled>CSV 저장</button>
      <button data-a="load">불러오기</button>
    </div>
    <label class="live"><input type="checkbox" data-a="loop"> 반복 재생 <output></output></label>
    <p class="tip" role="status"></p>
    <input type="file" accept=".csv" hidden>`;
  container.append(el);
  const $ = (s) => el.querySelector(s);
  const status = $('.tip'), btn = (a) => $(`[data-a=${a}]`);
  const deg = (id) => JOINTS.map((j) => +(twin[id].robot.joints[j].value / RAD).toFixed(2));

  let frames = [];            // {t, state[6], action[6]}
  let timer = 0, playing = 0, t0 = 0;
  const say = (t) => { status.textContent = t; };
  const ready = () => { btn('play').disabled = btn('save').disabled = !frames.length || !!timer; };

  function stopRec() {
    clearInterval(timer); timer = 0;
    btn('rec').textContent = '● 녹화 시작';
    ready();
    say(frames.length ? `${frames.length}프레임 · ${(frames.at(-1).t).toFixed(1)}초 녹화됨 (${HZ}Hz)` : '녹화된 내용이 없습니다.');
  }
  function startRec() {
    stopPlay();
    frames = []; t0 = performance.now();
    timer = setInterval(() => {
      frames.push({ t: (performance.now() - t0) / 1000, state: deg('omx_f'), action: deg('omx_l') });
      say(`녹화 중… ${frames.length}프레임 · ${frames.at(-1).t.toFixed(1)}초`);
    }, 1000 / HZ);
    btn('rec').textContent = '■ 녹화 끝내기';
    ready();
  }
  function stopPlay() {
    if (!playing) return;
    cancelAnimationFrame(playing); playing = 0;
    btn('play').textContent = '▶ 재생';
  }
  function play() {
    if (!frames.length) return;
    const start = performance.now();
    let i = 0;
    btn('play').textContent = '■ 재생 멈춤';
    const step = (now) => {
      const t = (now - start) / 1000;
      while (i < frames.length - 1 && frames[i + 1].t <= t) i++;
      // 저장된 OMX-F 관절 각도(state)를 화면 속 OMX-F에 그대로 적용한다.
      JOINTS.forEach((j, k) => twin.omx_f.set(j, frames[i].state[k]));
      if (t >= frames.at(-1).t) {
        if ($('[data-a=loop]').checked) return play();
        playing = 0; btn('play').textContent = '▶ 재생'; say('재생 끝'); return;
      }
      playing = requestAnimationFrame(step);
    };
    playing = requestAnimationFrame(step);
  }

  const header = ['timestamp', ...JOINTS.map((j) => `state.${j}`), ...JOINTS.map((j) => `action.${j}`)];
  function save() {
    const rows = frames.map((f) => [f.t.toFixed(3), ...f.state, ...f.action].join(','));
    const blob = new Blob([[header.join(','), ...rows].join('\n')], { type: 'text/csv' });
    const a = document.createElement('a');
    const ts = new Date().toISOString().slice(0, 19).replace(/[:T]/g, '-');
    a.href = URL.createObjectURL(blob);
    a.download = `omx_episode_${ts}.csv`;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  }
  async function load(file) {
    const [head, ...lines] = (await file.text()).trim().split(/\r?\n/);
    if (head.trim() !== header.join(',')) return say('이 프로그램이 저장한 CSV 형식이 아닙니다.');
    frames = lines.map((l) => {
      const v = l.split(',').map(Number);
      return { t: v[0], state: v.slice(1, 7), action: v.slice(7, 13) };
    }).filter((f) => f.state.concat(f.action).every(Number.isFinite));
    stopPlay(); ready();
    say(`${frames.length}프레임을 불러왔습니다.`);
  }

  el.addEventListener('click', (e) => {
    const a = e.target.dataset?.a;
    if (a === 'rec') timer ? stopRec() : startRec();
    else if (a === 'play') playing ? (stopPlay(), say('재생 멈춤')) : play();
    else if (a === 'save') save();
    else if (a === 'load') $('input[type=file]').click();
  });
  $('input[type=file]').addEventListener('change', (e) => { const f = e.target.files[0]; e.target.value = ''; if (f) load(f); });
  say('OMX-L로 OMX-F를 조종하면서 녹화하면 state(F)·action(L) 쌍이 만들어집니다.');
}
