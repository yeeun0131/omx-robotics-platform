// OMX-L의 관절 각도(도)를 AI Worker 팔의 관절 각도(rad)로 바꾼다.
//
// OMX-L은 관절이 5개, AI Worker 팔은 7개라서 관절을 하나씩 잇는 대신 팔의 모양을 닮게 한다.
//   위팔: OMX-L 어깨가 앞으로 기울면 위팔이 앞으로 올라간다.
//   아래팔: OMX-L의 앞부분이 향한 높이를 그대로 따라간다. 팔꿈치 각도는 여기서 계산한다.
//   7번 관절(손목 옆으로 꺾기)은 쓰지 않는다.
const RAD = Math.PI / 180;
const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

export function armPose(side, d) {
  const s = side === 'r' ? 1 : -1;                    // 왼팔은 좌우 방향이 반대
  const height = -(d.joint2 + d.joint3);              // OMX-L 앞부분이 향한 높이(수평이면 0도)
  const lift = clamp(d.joint2 + 1.6 * Math.max(0, height - 30), -40, 150); // 팔을 높이 들면 어깨도 함께 올라간다
  const elbow = clamp(90 + height - lift, 0, 150);
  const out = -s * d.joint1;                          // 바깥쪽으로 돌린 각도
  const open = clamp(8 + 0.6 * Math.max(0, out), 0, 95);
  const turn = clamp(out > 0 ? -0.6 * out : -0.9 * out, -75, 45);
  const twist = clamp(d.joint5, -90, 90);
  // 손등이 바깥을 향하도록 아래팔을 90도 돌려 둔다. 손목 굽힘은 7번이 아니라 6번 관절로 표현한다.
  const pose = {
    joint1: -lift, joint2: -s * open, joint3: s * turn, joint4: -elbow,
    joint5: s * 90 + twist, joint6: clamp(d.joint4 * 0.8, -80, 80), joint7: 0,
  };
  return Object.fromEntries(Object.entries(pose).map(([j, v]) => [`arm_${side}_${j}`, v * RAD]));
}

// grip: 0이면 손을 편 상태, 1이면 쥔 상태
export function handPose(side, grip) {
  const c = clamp(grip, 0, 1), s = side === 'r' ? 1 : -1, out = {};
  const set = (n, v) => { out[`finger_${side}_joint${n}`] = v * RAD; };
  set(1, 0); set(2, -s * (20 + 45 * c)); set(3, s * (8 + 38 * c)); set(4, s * (6 + 40 * c)); // 엄지
  [[5, -5], [9, 0], [13, 4], [17, 9]].forEach(([n, spread]) => {
    set(n, s * spread * -(1 - c)); set(n + 1, 6 + 66 * c); set(n + 2, 8 + 62 * c); set(n + 3, 5 + 38 * c);
  });
  return out;
}

// 쓰지 않는 팔의 자세: 자연스럽게 내린 팔
const rest = (side) => {
  const s = side === 'r' ? 1 : -1;
  return Object.fromEntries(Object.entries({ joint1: 14, joint2: -s * 10, joint3: 0, joint4: -22, joint5: s * 70, joint6: 0, joint7: 0 }).map(([j, v]) => [`arm_${side}_${j}`, v * RAD]));
};
export const REST = { r: rest('r'), l: rest('l') };
