// Shared Three.js 3D URDF Viewer for ROBOTIS OMX-F (Doosan Studio Light-Gray aesthetic)

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';

const DEG2RAD = Math.PI / 180;
const nums = (s, d) => (s ? s.trim().split(/\s+/).map(Number) : d);

function applyOrigin(obj, el) {
  const o = el && [...el.children].find((c) => c.tagName === 'origin');
  if (!o) return;
  obj.position.set(...nums(o.getAttribute('xyz'), [0, 0, 0]));
  obj.rotation.set(...nums(o.getAttribute('rpy'), [0, 0, 0]), 'ZYX');
}

function makeAxisTriad(size = 0.055) {
  const g = new THREE.Group();
  const axes = [
    [new THREE.Vector3(1, 0, 0), 0xdc2626],
    [new THREE.Vector3(0, 1, 0), 0x16a34a],
    [new THREE.Vector3(0, 0, 1), 0x2563eb],
  ];
  for (const [dir, color] of axes) {
    const arrow = new THREE.ArrowHelper(dir, new THREE.Vector3(0, 0, 0), size, color, size * 0.24, size * 0.14);
    g.add(arrow);
  }
  return g;
}

class UrdfRobot {
  constructor(name) {
    this.name = name;
    this.root = new THREE.Group();
    this.links = {};
    this.joints = {};
    this.meshes = [];
  }

  setJoint(name, rad) {
    const j = this.joints[name];
    if (!j) return;
    j.value = rad;
    j.node.quaternion.setFromAxisAngle(j.axis, rad);
    for (const m of Object.values(this.joints)) {
      if (m.mimic?.joint === name) {
        this.setJoint(m.name, rad * m.mimic.multiplier + m.mimic.offset);
      }
    }
  }
}

async function loadOmxUrdf() {
  const urdfText = await fetch('/models/omx_f.urdf').then((r) => {
    if (!r.ok) throw new Error(`URDF load failed: ${r.status}`);
    return r.text();
  });
  const xml = new DOMParser().parseFromString(urdfText, 'text/xml');
  const robot = new UrdfRobot('omx_f');
  const top = [...xml.documentElement.children];
  const stl = new STLLoader();

  await Promise.all(
    top
      .filter((e) => e.tagName === 'link')
      .map(async (el) => {
        const link = new THREE.Group();
        link.name = el.getAttribute('name');
        robot.links[link.name] = link;
        for (const v of [...el.children].filter((c) => c.tagName === 'visual')) {
          const meshEl = v.querySelector('mesh');
          if (!meshEl) continue;
          const file = meshEl.getAttribute('filename');
          const buf = await fetch(`/models/${file}`).then((r) => {
            if (!r.ok) throw new Error(`STL load failed: ${file}`);
            return r.arrayBuffer();
          });
          const geo = stl.parse(buf);
          geo.computeVertexNormals();
          const mat = new THREE.MeshStandardMaterial({
            color: 0xf4f6f9,
            roughness: 0.34,
            metalness: 0.12,
          });
          const m = new THREE.Mesh(geo, mat);
          m.castShadow = true;
          m.receiveShadow = true;
          applyOrigin(m, v);
          m.scale.set(...nums(meshEl.getAttribute('scale'), [1, 1, 1]));
          link.add(m);
          robot.meshes.push({ linkName: link.name, mesh: m });
        }
      }),
  );

  const children = new Set();
  for (const el of top.filter((e) => e.tagName === 'joint')) {
    const q = (t) => el.querySelector(t);
    const frame = new THREE.Group();
    const node = new THREE.Group();
    applyOrigin(frame, el);
    const child = q('child').getAttribute('link');
    robot.links[q('parent').getAttribute('link')].add(frame);
    frame.add(node);
    node.add(robot.links[child]);
    children.add(child);
    if (el.getAttribute('type') === 'fixed') continue;
    const mimic = q('mimic');
    robot.joints[el.getAttribute('name')] = {
      name: el.getAttribute('name'),
      node,
      value: 0,
      axis: new THREE.Vector3(...nums(q('axis')?.getAttribute('xyz'), [1, 0, 0])).normalize(),
      mimic: mimic && {
        joint: mimic.getAttribute('joint'),
        multiplier: Number(mimic.getAttribute('multiplier') ?? 1),
        offset: Number(mimic.getAttribute('offset') ?? 0),
      },
    };
  }
  for (const [n, l] of Object.entries(robot.links)) {
    if (!children.has(n)) robot.root.add(l);
  }
  return robot;
}

export class PendantViewer3D {
  constructor() {
    THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

    this.shellEl = document.getElementById('sharedViewerNode');
    this.mountEl = document.getElementById('viewerCanvasMount');
    this.msgEl = document.getElementById('viewerMsg');
    this.lblBase = document.getElementById('lblBase');
    this.lblUser = document.getElementById('lblUser');
    this.lblTcp = document.getElementById('lblTcp');

    this.robot = null;
    this.pendingSnap = null;
    this.pendingShowUser = false;
    this.finish = 'white'; // 'white' (Doosan) | 'dark' (ROBOTIS)
    this.activeCam = 'iso';
    this.showUserFrame = false;
    this.lastPoseKey = '';

    try {
      this.renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    } catch {
      this.msgEl.textContent = 'WebGL을 사용할 수 없습니다. Chrome/Firefox에서 열어 주세요.';
      this.renderer = null;
      return;
    }

    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.mountEl.appendChild(this.renderer.domElement);

    // Light studio gray matching Doosan Dr.Dart-Platform 3D Simulator
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xd8dce2);
    this.scene.fog = new THREE.Fog(0xd8dce2, 1.3, 3.2);

    this.camera = new THREE.PerspectiveCamera(36, 1, 0.01, 10);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 0.22;
    this.controls.maxDistance = 1.6;
    this.controls.target.set(0.08, 0.0, 0.12);

    // Studio Lighting
    const hemi = new THREE.HemisphereLight(0xffffff, 0x9ca3af, 1.05);
    hemi.position.set(0, 0, 2);
    this.scene.add(hemi);

    const key = new THREE.DirectionalLight(0xffffff, 1.1);
    key.position.set(0.9, -0.7, 1.3);
    key.castShadow = true;
    key.shadow.mapSize.set(1024, 1024);
    key.shadow.camera.near = 0.1;
    key.shadow.camera.far = 4.0;
    const sc = 0.5;
    key.shadow.camera.left = -sc;
    key.shadow.camera.right = sc;
    key.shadow.camera.top = sc;
    key.shadow.camera.bottom = -sc;
    this.scene.add(key);

    const rim = new THREE.DirectionalLight(0xcfe2ff, 0.45);
    rim.position.set(-0.8, 0.9, 0.7);
    this.scene.add(rim);

    // Ground plane + 50mm metric grid
    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(3.0, 3.0),
      new THREE.MeshStandardMaterial({ color: 0xc8cdd5, roughness: 0.9, metalness: 0.02 }),
    );
    floor.receiveShadow = true;
    floor.position.z = -0.0005;
    this.scene.add(floor);

    const grid = new THREE.GridHelper(1.2, 24, 0x64748b, 0x9aa3b0);
    grid.rotation.x = Math.PI / 2;
    this.scene.add(grid);

    // Frame triads
    this.baseTriad = makeAxisTriad(0.065);
    this.scene.add(this.baseTriad);

    this.userTriad = makeAxisTriad(0.055);
    this.userTriad.visible = false;
    this.scene.add(this.userTriad);

    this.tcpMarker = new THREE.Group();
    this.tcpMarker.add(makeAxisTriad(0.045));
    const tcpDot = new THREE.Mesh(
      new THREE.SphereGeometry(0.0045, 16, 16),
      new THREE.MeshBasicMaterial({ color: 0x1570ef }),
    );
    this.tcpMarker.add(tcpDot);

    this.waypointGroup = new THREE.Group();
    this.scene.add(this.waypointGroup);

    // 3D Planned Trajectory Preview Line (Blue = movel straight, Amber = movej curved)
    this.pathLine = null;
    this.lastPathKey = '';

    this.setCameraPreset('iso');

    this.resizeObs = new ResizeObserver(() => this.resize());
    this.resizeObs.observe(this.mountEl);

    this.initPromise = this._load();
    this._wireControls();
    this._loop();
  }

  async _load() {
    try {
      this.robot = await loadOmxUrdf();
      this.scene.add(this.robot.root);
      if (this.robot.links.link5) {
        this.robot.links.link5.add(this.tcpMarker);
      }
      this.applyFinish(this.finish);
      if (this.pendingSnap) {
        this.updateState(this.pendingSnap, this.pendingShowUser);
      }
      this.msgEl.classList.add('hidden');
    } catch (err) {
      this.msgEl.textContent = `3D 모델 로드 오류: ${err.message}`;
    }
  }

  _wireControls() {
    document.getElementById('vZoomIn').addEventListener('click', () => this.zoom(0.82));
    document.getElementById('vZoomOut').addEventListener('click', () => this.zoom(1.22));
    document.getElementById('vFinishBtn').addEventListener('click', () => {
      this.applyFinish(this.finish === 'white' ? 'dark' : 'white');
    });
    document.querySelectorAll('#viewerCamBar button').forEach((btn) => {
      btn.addEventListener('click', () => this.setCameraPreset(btn.dataset.cam));
    });
  }

  applyFinish(mode) {
    this.finish = mode;
    if (!this.robot) return;
    for (const { linkName, mesh } of this.robot.meshes) {
      if (mode === 'white') {
        const isBase = linkName === 'link0';
        const isGrip = linkName === 'link6' || linkName === 'link7';
        mesh.material.color.setHex(isBase ? 0x64748b : (isGrip ? 0x334155 : 0xf4f6f9));
        mesh.material.roughness = isGrip ? 0.48 : 0.30;
        mesh.material.metalness = isBase ? 0.25 : 0.1;
      } else {
        mesh.material.color.setHex(0x3a404c);
        mesh.material.roughness = 0.55;
        mesh.material.metalness = 0.3;
      }
    }
  }

  mountTo(slotEl) {
    if (!slotEl || this.shellEl.parentElement === slotEl) {
      this.resize();
      return;
    }
    slotEl.appendChild(this.shellEl);
    this.shellEl.classList.remove('hidden');
    requestAnimationFrame(() => this.resize());
  }

  resize() {
    if (!this.renderer) return;
    const w = this.mountEl.clientWidth;
    const h = this.mountEl.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  zoom(factor) {
    const dir = this.camera.position.clone().sub(this.controls.target);
    const dist = Math.max(this.controls.minDistance, Math.min(this.controls.maxDistance, dir.length() * factor));
    dir.normalize().multiplyScalar(dist);
    this.camera.position.copy(this.controls.target).add(dir);
    this.controls.update();
  }

  setCameraPreset(preset) {
    this.activeCam = preset;
    document.querySelectorAll('#viewerCamBar button').forEach((b) => {
      b.classList.toggle('active', b.dataset.cam === preset);
    });
    const t = new THREE.Vector3(0.08, 0.0, 0.12);
    const map = {
      iso: new THREE.Vector3(0.56, -0.50, 0.36),
      front: new THREE.Vector3(0.72, 0.0, 0.13),
      rear: new THREE.Vector3(-0.62, 0.0, 0.13),
      right: new THREE.Vector3(0.08, -0.68, 0.13),
      left: new THREE.Vector3(0.08, 0.68, 0.13),
      top: new THREE.Vector3(0.11, 0.0, 0.78),
    };
    this.controls.target.copy(t);
    this.camera.position.copy(map[preset] || map.iso);
    this.controls.update();
  }

  updateState(snap, showUserFrame = false) {
    this.pendingSnap = snap;
    this.pendingShowUser = showUserFrame;
    this.showUserFrame = showUserFrame;
    if (!this.robot) return;
    const q = snap.q_deg || [0, 0, 0, 0, 0];
    this.robot.setJoint('joint1', q[0] * DEG2RAD);
    this.robot.setJoint('joint2', q[1] * DEG2RAD);
    this.robot.setJoint('joint3', q[2] * DEG2RAD);
    this.robot.setJoint('joint4', q[3] * DEG2RAD);
    this.robot.setJoint('joint5', q[4] * DEG2RAD);
    this.robot.setJoint('gripper_joint_1', (snap.grip_deg || 0) * DEG2RAD);

    // Active TCP triad offset
    const tcp = snap.tcps?.[snap.active_tcp]?.xyz_mm || [91.93, -1.6, 0.0];
    this.tcpMarker.position.set(tcp[0] * 0.001, tcp[1] * 0.001, tcp[2] * 0.001);

    // User frame triad
    const uf = snap.user_frames?.[snap.active_user_frame];
    if (uf) {
      this.userTriad.position.set(uf.origin_mm[0] * 0.001, uf.origin_mm[1] * 0.001, uf.origin_mm[2] * 0.001);
      this.userTriad.rotation.set(
        (uf.rpy_deg[0] || 0) * DEG2RAD,
        (uf.rpy_deg[1] || 0) * DEG2RAD,
        (uf.rpy_deg[2] || 0) * DEG2RAD,
        'ZYX',
      );
      this.userTriad.visible = showUserFrame;
    }

    // Waypoint markers
    const poseKey = JSON.stringify(snap.poses || {});
    if (poseKey !== this.lastPoseKey) {
      this.lastPoseKey = poseKey;
      while (this.waypointGroup.children.length) {
        this.waypointGroup.remove(this.waypointGroup.children[0]);
      }
      const sphereGeo = new THREE.SphereGeometry(0.006, 12, 12);
      const mat = new THREE.MeshBasicMaterial({ color: 0xf59e0b });
      for (const pdata of Object.values(snap.poses || {})) {
        const px = pdata.posx_base;
        if (!px) continue;
        const m = new THREE.Mesh(sphereGeo, mat);
        m.position.set(px[0] * 0.001, px[1] * 0.001, px[2] * 0.001);
        this.waypointGroup.add(m);
      }
    }

    // Active / last planned trajectory polyline
    const pathPts = snap.active_path_mm || [];
    const pathKind = snap.active_path_kind || '';
    const pKey = `${pathKind}:${pathPts.length}:${pathPts[0]?.[0] ?? ''}:${pathPts[pathPts.length - 1]?.[2] ?? ''}`;
    if (pKey !== this.lastPathKey) {
      this.lastPathKey = pKey;
      if (this.pathLine) {
        this.scene.remove(this.pathLine);
        this.pathLine.geometry.dispose();
        this.pathLine.material.dispose();
        this.pathLine = null;
      }
      if (pathPts.length >= 2) {
        const verts = pathPts.map((p) => new THREE.Vector3(p[0] * 0.001, p[1] * 0.001, p[2] * 0.001));
        const geo = new THREE.BufferGeometry().setFromPoints(verts);
        const color = pathKind === 'movel' ? 0x1570ef : 0xf59e0b;
        const mat = new THREE.LineBasicMaterial({ color, linewidth: 2 });
        this.pathLine = new THREE.Line(geo, mat);
        this.scene.add(this.pathLine);
      }
    }
  }

  _projectLabel(el, worldPos) {
    const w = this.mountEl.clientWidth;
    const h = this.mountEl.clientHeight;
    if (!w || !h) return;
    const v = worldPos.clone().project(this.camera);
    if (v.z > 1) {
      el.classList.add('hidden');
      return;
    }
    el.classList.remove('hidden');
    el.style.left = `${(v.x * 0.5 + 0.5) * w}px`;
    el.style.top = `${(-v.y * 0.5 + 0.5) * h}px`;
  }

  _loop() {
    requestAnimationFrame(() => this._loop());
    if (!this.renderer || this.shellEl.offsetParent === null) return;
    this.controls.update();
    this.renderer.render(this.scene, this.camera);

    this._projectLabel(this.lblBase, new THREE.Vector3(0, 0, -0.015));
    if (this.showUserFrame) {
      this._projectLabel(this.lblUser, this.userTriad.position.clone().add(new THREE.Vector3(0, 0, -0.018)));
    } else {
      this.lblUser.classList.add('hidden');
    }
    if (this.robot) {
      const wp = new THREE.Vector3();
      this.tcpMarker.getWorldPosition(wp);
      wp.z += 0.02;
      this._projectLabel(this.lblTcp, wp);
    }
  }
}
