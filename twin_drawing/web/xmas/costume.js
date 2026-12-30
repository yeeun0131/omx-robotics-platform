// 산타(OMX-L)와 루돌프(OMX-F) 의상. 링크에 붙어 관절을 따라 움직인다.
import * as THREE from 'three';
import { add, around, ball, between, box, part, taper } from './paint.js';
import { wreath } from './scenery.js';

const RED = '#d3101f', FUR = '#eef4ff', GOLD = '#ffbe3a';

// 보송한 털 띠: 작은 털뭉치를 고리 모양으로 빽빽하게 심는다. axis는 고리가 감싸는 방향.
function fur(R, r, center, axis) {
  return Array.from({ length: 90 }, () => {
    const a = between(0, 2 * Math.PI), b = between(0, 2 * Math.PI), q = R + Math.cos(b) * r * 0.55, h = Math.sin(b) * r * 0.55;
    const [u, v] = [Math.cos(a) * q, Math.sin(a) * q];
    const p = axis === 'x' ? [h, u, v] : [u, v, h];
    return part(ball(r * between(0.5, 0.72), ...p.map((c, i) => c + center[i]), 7), FUR, { glow: 0.2 });
  });
}
function eyes(x, y, z, r) {
  return [-1, 1].flatMap((s) => [part(ball(r, x, s * y, z, 18), '#ffffff', { glow: 0.55 }), part(ball(r * 0.62, x + r * 0.6, s * y, z, 14), '#1a0d08'),
    part(ball(r * 0.22, x + r * 1.12, s * y + r * 0.2, z + r * 0.28, 8), '#ffffff', { glow: 2 })]);
}

function santa({ link1, link3, link4, link5 }) {
  // 벨벳 모자: 뒤로 휘어 처지고 끝에 방울이 달렸다.
  add(link4, [part(taper([[0.012, 0, 0.024], [0.011, 0, 0.042], [0.002, 0, 0.064], [-0.018, 0, 0.078], [-0.038, 0, 0.074], [-0.052, 0, 0.056]], [0.0265, 0.0245, 0.019, 0.0135, 0.0085, 0.004], 40, 24), RED, { glow: 0.16 }),
    ...fur(0.0255, 0.0098, [0.012, 0, 0.027], 'z'),
    ...Array.from({ length: 40 }, () => { const v = new THREE.Vector3().randomDirection().multiplyScalar(0.0065); return part(ball(0.0042, -0.054 + v.x, v.y, 0.05 + v.z, 6), FUR, { glow: 0.3 }); })]);
  // 곱슬곱슬한 수염: 끝이 말린 털 가닥을 겹친다.
  const locks = [];
  for (const [row, z, drop, wide, n] of [[0, 0.017, 0.03, 0.021, 9], [1, 0.012, 0.04, 0.017, 7], [2, 0.01, 0.047, 0.011, 5]]) {
    for (let i = 0; i < n; i++) {
      const s = (i / (n - 1)) * 2 - 1, y = s * wide, x = 0.083 + row * 0.0035 - s * s * 0.006, len = drop * (1 - 0.42 * s * s), curl = s >= 0 ? 1 : -1;
      locks.push(part(taper([[x, y, z], [x + 0.005, y * 1.1, z - len * 0.4], [x + 0.003, y * 0.9 + curl * 0.003, z - len * 0.78], [x + 0.004, y * 0.72 - curl * 0.003, z - len]],
        [0.0055, 0.0075, 0.0055, 0.0012], 14, 9), FUR, { glow: 0.06 }));
    }
  }
  for (const s of [-1, 1]) {
    locks.push(part(taper([[0.092, s * 0.001, 0.016], [0.0945, s * 0.009, 0.0145], [0.09, s * 0.019, 0.0145], [0.085, s * 0.0265, 0.0205]], [0.005, 0.0064, 0.004, 0.0008], 16, 10), '#ffffff', { glow: 0.12 }));
    locks.push(part(taper([[0.089, s * 0.004, 0.0445], [0.09, s * 0.0105, 0.0475], [0.086, s * 0.0175, 0.0445]], [0.0018, 0.0028, 0.001], 8, 8), '#ffffff', { glow: 0.35 }));
    locks.push(part(ball(0.0056, 0.087, s * 0.0165, 0.022, 14), '#ff8f7a', { glow: 0.3 }));
  }
  locks.push(part(ball(0.0068, 0.093, 0, 0.0225, 18), '#ff9d80', { glow: 0.4 }));
  add(link5, [...locks, ...eyes(0.0865, 0.0098, 0.0345, 0.0072)]);
  // 가죽 허리띠와 금 버클, 소매 털
  add(link1, [part(new THREE.CylinderGeometry(0.0205, 0.0205, 0.0115, 40).rotateX(Math.PI / 2).translate(0, 0, 0.027), '#15110f'),
    ...[[0, 0.0068, 0.019, 0.0032], [0, -0.0068, 0.019, 0.0032], [0.008, 0, 0.0032, 0.0168], [-0.008, 0, 0.0032, 0.0168], [0.003, 0, 0.011, 0.0022]].map(([y, z, sy, sz]) => part(box(0.004, sy, sz, 0.0212, y, 0.027 + z), GOLD, { glow: 0.55 })),
    ...fur(0.0215, 0.0085, [0, 0, 0.012], 'z')]);
  add(link3, fur(0.0195, 0.009, [0.112, 0, 0], 'x'));
}

function rudolph({ link3, link4, link5 }) {
  const horn = (points, radii) => part(taper(points, radii, 20, 10), '#c58a4e', { glow: 0.28 });
  add(link4, [
    ...[-1, 1].flatMap((s) => [
      horn([[0.006, s * 0.011, 0.02], [-0.002, s * 0.024, 0.045], [-0.006, s * 0.045, 0.066], [0.002, s * 0.052, 0.09], [0.01, s * 0.047, 0.108]], [0.0052, 0.0046, 0.0038, 0.003, 0.0009]),
      horn([[-0.001, s * 0.023, 0.043], [0.013, s * 0.026, 0.056], [0.019, s * 0.022, 0.074]], [0.0038, 0.0032, 0.0008]),
      horn([[-0.005, s * 0.041, 0.062], [-0.008, s * 0.058, 0.07], [-0.004, s * 0.069, 0.088]], [0.0034, 0.0029, 0.0008]),
      horn([[-0.001, s * 0.052, 0.084], [0.004, s * 0.062, 0.094], [0.008, s * 0.064, 0.106]], [0.0026, 0.0021, 0.0007]),
      part(ball(0.0115, 0, 0, 0, 18).scale(0.42, 1.35, 0.72).rotateX(s * 0.35).translate(0, s * 0.033, 0.021), '#9a5a2a', { glow: 0.2 }),
      part(ball(0.0075, 0, 0, 0, 14).scale(0.4, 1.3, 0.7).rotateX(s * 0.35).translate(0.0028, s * 0.034, 0.021), '#ffb79a', { glow: 0.25 }),
      // 뿔에 감은 꼬마전구
      ...[[0.0, 0.0245, 0.052, 0], [-0.002, 0.047, 0.072, 1], [0.006, 0.0535, 0.093, 2], [0.0175, 0.0275, 0.062, 3], [-0.004, 0.067, 0.082, 1]].map(([x, y, z, c]) => part(ball(0.0034, x + 0.004, s * y, z, 8), ['#ff2a2a', '#ffc02a', '#25e060', '#3a96ff'][c], { glow: 3, phase: (c * 0.27 + (s + 1) * 0.2) % 1 })),
    ]),
    ...eyes(0.0385, 0.0135, 0.0185, 0.0068),
  ]);
  add(link5, [part(ball(0.0115, 0.062, 0, 0.03, 24), '#ff1424', { glow: 2.6 })]); // 빨간 코
  // 빨간 가죽 목걸이와 방울
  add(link3, [part(new THREE.TorusGeometry(0.0262, 0.0048, 12, 44).rotateY(Math.PI / 2).translate(0.138, 0, -0.004), '#c5101f', { glow: 0.2 }),
    ...around(11, (a) => { const y = Math.cos(a) * 0.031, z = -0.004 + Math.sin(a) * 0.031; return [part(ball(0.0062, 0.138, y, z, 16), GOLD, { glow: 0.45 }), part(box(0.0128, 0.0014, 0.0014, 0.138, y, z), '#4a2c08')]; }).flat()]);
}

// 의상을 입히고, 보이거나 숨기는 함수를 돌려준다.
export function costume(robot) {
  // 링크마다 의상 묶음을 하나씩 두면 관절을 따라 움직이고 한꺼번에 숨길 수 있다.
  const groups = {};
  for (const [name, link] of Object.entries(robot.links)) link.add(groups[name] = new THREE.Group());
  const base = new THREE.Group();
  robot.root.add(base);
  (robot.name === 'omx_l' ? santa : rudolph)(groups);
  wreath(base);
  return (on) => { for (const g of [base, ...Object.values(groups)]) g.visible = on; };
}
