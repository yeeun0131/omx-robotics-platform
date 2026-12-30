// 빛나는 투명 재질: 가장자리일수록 밝다.
import * as THREE from 'three';

const vertexShader = `
  varying vec3 vNormal2, vView, vWorld;
  void main() {
    vec4 p = modelViewMatrix * vec4(position, 1.0);
    vWorld = (modelMatrix * vec4(position, 1.0)).xyz;
    vec3 n = normalMatrix * normal;
    vNormal2 = n / max(length(n), 1e-5);
    vView = normalize(-p.xyz);
    gl_Position = projectionMatrix * p;
  }`;
const fragmentShader = `
  uniform vec3 color;
  uniform float base, scanline;
  varying vec3 vNormal2, vView, vWorld;
  void main() {
    // 길이가 0인 법선이나 음수의 거듭제곱은 그래픽카드에 따라 깨진 값(NaN)이 되므로 막는다.
    vec3 n = vNormal2 / max(length(vNormal2), 1e-5), v = vView / max(length(vView), 1e-5);
    float rim = pow(clamp(1.0 - abs(dot(n, v)), 0.0, 1.0), 1.6);
    float scan = 1.0 - scanline * step(fract(vWorld.z * 260.0), 0.5);
    gl_FragColor = vec4(color * (base + 0.85 * rim) * scan, 1.0);
  }`;

export const ADD = { transparent: true, depthWrite: false, blending: THREE.AdditiveBlending };
// base: 면 전체의 밝기, scanline: 가로줄 무늬의 진하기
export const holo = (hex, base, scanline = 0) => new THREE.ShaderMaterial({ ...ADD, vertexShader, fragmentShader,
  uniforms: { color: { value: new THREE.Color(hex) }, base: { value: base }, scanline: { value: scanline } } });
// 색 없이 깊이만 그린다. 먼저 그려 두면 내부 부품이 겹쳐 뭉개지지 않는다.
export const depthOnly = new THREE.MeshBasicMaterial({ colorWrite: false });
