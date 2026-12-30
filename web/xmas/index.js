// 크리스마스 세계: 배경을 모으고 시간에 따라 움직인다.
import * as THREE from 'three';
import { shared } from './paint.js';
import { ice, snowfall, snowfield } from './ground.js';
import { scenery } from './scenery.js';
import { sky } from './sky.js';

export { costume } from './costume.js';
export { HORIZON } from './paint.js';

export function winter() {
  const group = new THREE.Group();
  const snow = snowfall(), pond = ice(snow);
  group.add(sky(), snowfield(), pond.mesh, snow);
  const move = scenery(group);
  move(0, 0);
  return {
    group,
    setQuality(high) {
      pond.setMirror(high);
      snow.geometry.setDrawRange(0, high ? Infinity : 1000);
    },
    // nose: 루돌프 코의 위치
    tick(dt, sparks, nose) {
      const time = shared.time.value += dt;
      if (nose) shared.lamps.value[0].set(nose.x, nose.y, nose.z, 0.45 + 0.2 * Math.sin(time * 2.6));
      move(time, dt, sparks);
    },
    resize: (height) => group.traverse((o) => { if (o.material?.uniforms?.height) o.material.uniforms.height.value = height; }),
  };
}
