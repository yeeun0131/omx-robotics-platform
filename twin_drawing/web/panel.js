// 로봇별 조작 패널: 슬라이더, 자세 버튼, 실물 따라가기
const RAD = Math.PI / 180;

// draw: 화면 다시 그리기, onChange(관절, 각도): 값이 바뀔 때마다 부른다
export function buildPanel(cfg, robot, draw, onChange) {
  const el = document.createElement('section');
  el.className = cfg.id;
  el.innerHTML = `<header><h2>${cfg.title} <small>${cfg.role}</small></h2><div class="poses"></div></header>
    <label class="live" hidden><input type="checkbox" checked> 실물 따라가기 <output></output></label>
    ${cfg.leader ? '<label class="live mirror"><input type="checkbox"> OMX-L로 조종 <output>화면에서만</output></label>' : ''}
    <div class="rows"></div>${cfg.tip ? '<p class="tip">끝점 <output></output></p>' : ''}`;
  const rows = {};
  const refresh = () => {
    if (cfg.tip) {
      const p = robot.linkPosition(cfg.tip);
      el.querySelector('.tip output').textContent =
        ['x', 'y', 'z'].map((a) => `${a} ${(p[a] * 1000).toFixed(0)}`).join('  ') + ' mm';
    }
    draw();
  };
  // 이후 단계에서 실물 관절값도 이 함수로 들어온다. 값의 단위는 도(°).
  const set = (joint, deg, from) => {
    const [lo, hi] = cfg.limits[joint];
    // 실물에서 읽은 값은 범위를 벗어나도 그대로 보여준다.
    const v = from === 'live' ? deg : Math.min(hi, Math.max(lo, deg));
    if (Number.isNaN(v)) return refreshRow(joint);
    robot.setJoint(joint, v * RAD);
    refreshRow(joint, from);
    refresh();
    onChange(joint, v);
  };
  const refreshRow = (joint, from) => {
    const deg = robot.joints[joint].value / RAD;
    const { range, num } = rows[joint];
    if (from !== range) range.value = deg;
    if (from !== num) num.value = deg.toFixed(1);
  };
  for (const [joint, [lo, hi]] of Object.entries(cfg.limits)) {
    const row = document.createElement('div');
    row.className = 'row';
    row.innerHTML = `<label for="${cfg.id}-${joint}">${cfg.labels[joint]}</label>
      <input type="range" id="${cfg.id}-${joint}" min="${lo}" max="${hi}" step="0.1" value="0">
      <span><input type="number" aria-label="${cfg.title} ${cfg.labels[joint]} 각도" min="${lo}" max="${hi}" step="1" value="0.0">°</span>`;
    const [range, num] = row.querySelectorAll('input');
    rows[joint] = { range, num };
    range.addEventListener('input', () => set(joint, range.valueAsNumber, range));
    num.addEventListener('change', () => set(joint, num.valueAsNumber));
    el.querySelector('.rows').append(row);
  }
  for (const [name, values] of Object.entries(cfg.poses)) {
    const b = document.createElement('button');
    b.textContent = name;
    b.addEventListener('click', () => Object.keys(cfg.limits).forEach((j, i) => set(j, values[i])));
    el.querySelector('.poses').append(b);
  }
  (document.querySelector('#arms-pane') || document.querySelector('#panel')).append(el);
  Object.keys(cfg.limits).forEach((j, i) => set(j, cfg.poses[cfg.first ?? '홈'][i]));

  // 실물 상태 반영. data가 없으면 연결되지 않은 것이다.
  const live = el.querySelector('.live:not(.mirror)');
  const mirror = el.querySelector('.mirror input');
  const follow = live.querySelector('input');
  let data = null;
  const lock = () => el.querySelectorAll('.rows input, .poses button')
    .forEach((i) => { i.disabled = (!!data && follow.checked) || !!mirror?.checked; });
  const apply = () => { if (data && follow.checked) for (const [j, d] of Object.entries(data.deg)) set(j, d, 'live'); };
  // 실물 따라가기와 OMX-L로 조종은 둘 중 하나만 켤 수 있다.
  follow.addEventListener('change', () => {
    if (follow.checked && mirror) mirror.checked = false;
    lock(); apply();
  });
  // 리더의 각도를 팔로워에 옮긴다. 화면 속 로봇만 움직이고 실물에는 아무것도 보내지 않는다.
  const fromLeader = (joint, deg) => {
    if (mirror?.checked) set(joint, joint === 'gripper_joint_1' ? -deg : deg); // 그리퍼는 부호가 반대
  };
  mirror?.addEventListener('change', () => {
    follow.checked = !mirror.checked;
    lock(); apply();
    if (mirror.checked) for (const j of Object.keys(cfg.limits)) fromLeader(j, window.twin[cfg.leader].robot.joints[j].value / RAD);
  });
  const setLive = (next) => {
    const changed = !data !== !next;
    data = next;
    live.hidden = !data;
    if (changed) lock();
    apply();
  };
  // 숫자가 너무 빨리 바뀌지 않도록 읽기 속도와 지연은 따로 갱신한다.
  const showStats = (ms) => { live.querySelector('output').textContent = data ? `초당 ${data.hz}회 · 지연 ${ms} ms` : ''; };
  return { robot, set, setLive, showStats, fromLeader };
}
