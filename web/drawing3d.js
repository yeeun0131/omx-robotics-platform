// Three.js 3D 홀로그램 펜(TCP), 눈금 드로잉 보드, 안전 박스, 꼬리 제거 필터 & 두께 조절 3D 펜 궤적 모듈
import * as THREE from 'three';

export const BOUNDS = {
  x_min: 0.10,
  x_max: 0.26,
  y_min: -0.13,
  y_max: 0.13,
  z_min: 0.015,
  z_max: 0.15,
};

export const TRAIL_COLORS = {
  cyan: 0x35e0ff,
  red: 0xff4f4f,
  green: 0x33d977,
  yellow: 0xffe126,
  magenta: 0xff4fa3,
  orange: 0xff942e,
};

// Liang-Barsky segment-rectangle subtraction: returns 0, 1, or 2 pieces of [p0, p1] outside rect
export function subtractRectFromSegment(p0, p1, rect) {
  const x0 = Math.min(rect.x_min, rect.x_max);
  const x1 = Math.max(rect.x_min, rect.x_max);
  const y0 = Math.min(rect.y_min, rect.y_max);
  const y1 = Math.max(rect.y_min, rect.y_max);
  if (x1 - x0 <= 1e-6 || y1 - y0 <= 1e-6) return [[p0, p1]];

  const dx = p1[0] - p0[0];
  const dy = p1[1] - p0[1];
  let te = 0.0;
  let tl = 1.0;
  const checks = [[-dx, p0[0] - x0], [dx, x1 - p0[0]], [-dy, p0[1] - y0], [dy, y1 - p0[1]]];

  for (const [pk, qk] of checks) {
    if (Math.abs(pk) < 1e-12) {
      if (qk <= 1e-9) return [[p0, p1]];
    } else {
      const t = qk / pk;
      if (pk < 0) {
        if (t > te) te = t;
      } else if (t < tl) {
        tl = t;
      }
      if (te >= tl - 1e-7) return [[p0, p1]];
    }
  }

  const out = [];
  if (te > 1e-6) {
    const m0 = [p0[0] + te * dx, p0[1] + te * dy];
    if (Math.hypot(m0[0] - p0[0], m0[1] - p0[1]) > 1e-6) out.push([p0, m0]);
  }
  if (tl < 1.0 - 1e-6) {
    const m1 = [p0[0] + tl * dx, p0[1] + tl * dy];
    if (Math.hypot(p1[0] - m1[0], p1[1] - m1[1]) > 1e-6) out.push([m1, p1]);
  }
  return out;
}

export function clipStrokeAgainstRects(stroke, rects, wasClosed = false) {
  if (stroke.length < 2) return [];
  if (!rects?.length) return [stroke];

  const kept = [];
  for (let i = 0; i < stroke.length - 1; i++) {
    let pieces = [[stroke[i], stroke[i + 1]]];
    for (const r of rects) {
      const next = [];
      for (const [a, b] of pieces) next.push(...subtractRectFromSegment(a, b, r));
      pieces = next;
      if (!pieces.length) break;
    }
    kept.push(...pieces);
  }
  if (!kept.length) return [];

  const subs = [];
  let cur = [kept[0][0], kept[0][1]];
  for (let i = 1; i < kept.length; i++) {
    const [a, b] = kept[i];
    const last = cur[cur.length - 1];
    if (Math.hypot(a[0] - last[0], a[1] - last[1]) <= 1e-5) {
      cur.push(b);
    } else {
      if (cur.length >= 2) subs.push(cur);
      cur = [a, b];
    }
  }
  if (cur.length >= 2) subs.push(cur);

  if (wasClosed && subs.length >= 2) {
    const endLast = subs[subs.length - 1][subs[subs.length - 1].length - 1];
    const startFirst = subs[0][0];
    if (Math.hypot(endLast[0] - startFirst[0], endLast[1] - startFirst[1]) <= 1e-4) {
      subs[0] = [...subs[subs.length - 1], ...subs[0].slice(1)];
      subs.pop();
    }
  }
  return subs;
}

// WebGL ignores LineBasicMaterial.linewidth (>1px), so build a lightweight 6-sided 3D tube mesh
function buildStrokeTubeGeometry(pts, radius, radialSegs = 6) {
  if (pts.length === 1) {
    const g = new THREE.SphereGeometry(radius, 8, 8);
    g.translate(pts[0].x, pts[0].y, pts[0].z);
    return g;
  }

  const n = pts.length;
  const positions = [];
  const indices = [];
  const tangents = [];
  const tmp = new THREE.Vector3();
  const tPrev = new THREE.Vector3();
  const tNext = new THREE.Vector3();

  for (let i = 0; i < n; i++) {
    if (i === 0) {
      tmp.subVectors(pts[1], pts[0]);
    } else if (i === n - 1) {
      tmp.subVectors(pts[n - 1], pts[n - 2]);
    } else {
      tPrev.subVectors(pts[i], pts[i - 1]).normalize();
      tNext.subVectors(pts[i + 1], pts[i]).normalize();
      tmp.addVectors(tPrev, tNext);
    }
    if (tmp.lengthSq() < 1e-12) tmp.set(1, 0, 0);
    else tmp.normalize();
    tangents.push(tmp.clone());
  }

  const up = new THREE.Vector3();
  const normal = new THREE.Vector3();
  const binormal = new THREE.Vector3();

  for (let i = 0; i < n; i++) {
    const p = pts[i];
    const t = tangents[i];
    if (Math.abs(t.z) > 0.92) up.set(1, 0, 0);
    else up.set(0, 0, 1);
    normal.crossVectors(t, up).normalize();
    binormal.crossVectors(t, normal).normalize();

    for (let k = 0; k < radialSegs; k++) {
      const ang = (2 * Math.PI * k) / radialSegs;
      const ca = Math.cos(ang) * radius;
      const sa = Math.sin(ang) * radius;
      positions.push(
        p.x + normal.x * ca + binormal.x * sa,
        p.y + normal.y * ca + binormal.y * sa,
        p.z + normal.z * ca + binormal.z * sa,
      );
    }
  }

  for (let i = 0; i < n - 1; i++) {
    const base0 = i * radialSegs;
    const base1 = (i + 1) * radialSegs;
    for (let k = 0; k < radialSegs; k++) {
      const nk = (k + 1) % radialSegs;
      const a = base0 + k;
      const b = base0 + nk;
      const c = base1 + nk;
      const d = base1 + k;
      indices.push(a, b, c, a, c, d);
    }
  }

  // Start & end cap center vertices
  const startCenterIdx = positions.length / 3;
  positions.push(pts[0].x, pts[0].y, pts[0].z);
  const endCenterIdx = positions.length / 3;
  positions.push(pts[n - 1].x, pts[n - 1].y, pts[n - 1].z);

  const lastBase = (n - 1) * radialSegs;
  for (let k = 0; k < radialSegs; k++) {
    const nk = (k + 1) % radialSegs;
    indices.push(startCenterIdx, nk, k);
    indices.push(endCenterIdx, lastBase + k, lastBase + nk);
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setIndex(indices);
  return geo;
}

export class Drawing3D {
  constructor(followerRobot, drawFn, { attachPen = true } = {}) {
    this.robot = followerRobot;
    this.draw = drawFn;
    this.drawingZ = 0.025;
    this.zTolerance = 0.0022; // 2.2mm strict plane gate to eliminate Approach/Home tails
    this.maxVerticalStep = 0.00055; // ignore frames where Z is actively descending/lifting
    this.minStep = 0.0012;
    this.jumpSplit = 0.04;
    this.lineWidthMm = 2.5;
    this.colorName = 'cyan';
    this.alwaysDraw = false;
    this.penSignal = null; // 컨트롤러가 알려 주는 펜 상태 (true=그리는 중, false=공중 이동, null=신호 없음)
    this.enabled = true;
    this.outOfBounds = false;
    this.isDrawingNow = false;
    this.lastTip = new THREE.Vector3();
    this.prevZ = null;
    this.settledFrames = 0;
    this.onTipUpdate = null;

    this.group = new THREE.Group();
    this.group.name = 'drawing_3d_group';
    this.robot.root.add(this.group);

    this.strokesGroup = new THREE.Group();
    this.group.add(this.strokesGroup);
    this.strokes = []; // [{ points: Vector3[], mesh: THREE.Mesh, radius: number }]
    this.currentStroke = null;
    this.excludeRects = [];
    this.inExclusionNow = false;

    this._buildCanvasAndBox();
    this._buildTipSphere();
    if (attachPen) this._attachStylusPen();
    this.setLineWidthMm(this.lineWidthMm);
    this.update();
  }

  _attachStylusPen() {
    const link5 = this.robot.links?.link5;
    if (!link5) return;

    this.penGroup = new THREE.Group();
    this.penGroup.name = 'hologram_stylus_pen';

    const alignToX = (mesh, xCenter) => {
      mesh.rotation.z = -Math.PI / 2;
      mesh.position.set(xCenter, -0.0016, 0);
      this.penGroup.add(mesh);
    };

    // Extra stylus protrusion beyond gripper fingertips (35 mm, synced with Rust `PEN_TIP_EXT_M`)
    const penExt = 0.035;
    const barrelLen = 0.054 + penExt;
    const barrelCenter = 0.014 + barrelLen * 0.5;
    const barrelGeo = new THREE.CylinderGeometry(0.0046, 0.0046, barrelLen, 20);
    this.penBarrelMat = new THREE.MeshBasicMaterial({
      color: 0x7be8ff,
      transparent: true,
      opacity: 0.72,
    });
    alignToX(new THREE.Mesh(barrelGeo, this.penBarrelMat), barrelCenter);

    const barrelEdge = new THREE.LineSegments(
      new THREE.EdgesGeometry(barrelGeo, 25),
      new THREE.LineBasicMaterial({ color: 0xd8f3ff, transparent: true, opacity: 0.55 }),
    );
    alignToX(barrelEdge, barrelCenter);

    const collarGeo = new THREE.CylinderGeometry(0.0054, 0.0050, 0.008, 20);
    this.penCollarMat = new THREE.MeshBasicMaterial({ color: 0xffa53d });
    alignToX(new THREE.Mesh(collarGeo, this.penCollarMat), 0.072 + penExt);

    const nibGeo = new THREE.CylinderGeometry(0.0009, 0.0046, 0.01593, 20);
    this.penNibMat = new THREE.MeshBasicMaterial({ color: TRAIL_COLORS[this.colorName] });
    this.penNibMesh = new THREE.Mesh(nibGeo, this.penNibMat);
    alignToX(this.penNibMesh, 0.083965 + penExt);

    this.penTipNode = new THREE.Object3D();
    this.penTipNode.position.set(0.09193 + penExt, -0.0016, 0);
    this.penGroup.add(this.penTipNode);

    link5.add(this.penGroup);
  }

  _buildCanvasAndBox() {
    const sx = BOUNDS.x_max - BOUNDS.x_min;
    const sy = BOUNDS.y_max - BOUNDS.y_min;
    const sz = BOUNDS.z_max - BOUNDS.z_min;
    const cx = 0.5 * (BOUNDS.x_min + BOUNDS.x_max);
    const cy = 0.5 * (BOUNDS.y_min + BOUNDS.y_max);
    const cz = 0.5 * (BOUNDS.z_min + BOUNDS.z_max);

    this.boardGroup = new THREE.Group();
    this.group.add(this.boardGroup);

    const planeGeo = new THREE.PlaneGeometry(sx, sy);
    this.planeMat = new THREE.MeshBasicMaterial({
      color: 0x134a69,
      transparent: true,
      opacity: 0.28,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.plane = new THREE.Mesh(planeGeo, this.planeMat);
    this.plane.position.set(cx, cy, 0);
    this.boardGroup.add(this.plane);

    const gridPts = [];
    for (let x = BOUNDS.x_min + 0.02; x < BOUNDS.x_max - 1e-4; x += 0.02) {
      gridPts.push(new THREE.Vector3(x, BOUNDS.y_min, 0.0002), new THREE.Vector3(x, BOUNDS.y_max, 0.0002));
    }
    for (let y = BOUNDS.y_min + 0.02; y < BOUNDS.y_max - 1e-4; y += 0.02) {
      gridPts.push(new THREE.Vector3(BOUNDS.x_min, y, 0.0002), new THREE.Vector3(BOUNDS.x_max, y, 0.0002));
    }
    const gridGeo = new THREE.BufferGeometry().setFromPoints(gridPts);
    this.gridMat = new THREE.LineBasicMaterial({ color: 0x35e0ff, transparent: true, opacity: 0.18 });
    this.boardGrid = new THREE.LineSegments(gridGeo, this.gridMat);
    this.boardGroup.add(this.boardGrid);

    const borderGeo = new THREE.EdgesGeometry(new THREE.PlaneGeometry(sx, sy));
    this.borderMat = new THREE.LineBasicMaterial({ color: 0x35e0ff, transparent: true, opacity: 0.72 });
    this.border = new THREE.LineSegments(borderGeo, this.borderMat);
    this.border.position.set(cx, cy, 0.0003);
    this.boardGroup.add(this.border);

    this.exclusionGroup = new THREE.Group();
    this.boardGroup.add(this.exclusionGroup);

    this.boardGroup.position.z = this.drawingZ - 0.0008;

    const boxGeo = new THREE.EdgesGeometry(new THREE.BoxGeometry(sx, sy, sz));
    this.boxMat = new THREE.LineDashedMaterial({
      color: 0x33d977,
      dashSize: 0.008,
      gapSize: 0.005,
      transparent: true,
      opacity: 0.78,
    });
    this.safetyBox = new THREE.LineSegments(boxGeo, this.boxMat);
    this.safetyBox.computeLineDistances();
    this.safetyBox.position.set(cx, cy, cz);
    this.group.add(this.safetyBox);
  }

  _buildTipSphere() {
    const geo = new THREE.SphereGeometry(0.0022, 16, 16);
    this.tipMat = new THREE.MeshBasicMaterial({ color: TRAIL_COLORS.cyan });
    this.tipMesh = new THREE.Mesh(geo, this.tipMat);
    this.group.add(this.tipMesh);
  }

  setLook(look) {
    if (look === 'light') {
      this.planeMat.color.setHex(0xffffff);
      this.planeMat.opacity = 0.62;
      this.borderMat.color.setHex(0x00a6c8);
      this.gridMat.color.setHex(0x00a6c8);
      if (this.penBarrelMat) this.penBarrelMat.color.setHex(0x1b6d85);
    } else if (look === 'xmas') {
      this.planeMat.color.setHex(0x1f3668);
      this.planeMat.opacity = 0.30;
      this.borderMat.color.setHex(0xffa24d);
      this.gridMat.color.setHex(0xffa24d);
      if (this.penBarrelMat) this.penBarrelMat.color.setHex(0xffd29e);
    } else {
      this.planeMat.color.setHex(0x134a69);
      this.planeMat.opacity = 0.28;
      this.borderMat.color.setHex(0x35e0ff);
      this.gridMat.color.setHex(0x35e0ff);
      if (this.penBarrelMat) this.penBarrelMat.color.setHex(0x7be8ff);
    }
    this.draw();
  }

  setBoxVisible(vis) {
    this.safetyBox.visible = !!vis;
    this.boardGroup.visible = !!vis;
    this.draw();
  }

  setPenSignal(v) {
    const next = v === null || v === undefined ? null : !!v;
    if (next === this.penSignal) return;
    this.penSignal = next;
    this._finishCurrentStroke(false);
  }

  setAlwaysDraw(on) {
    this.alwaysDraw = !!on;
    if (!on) this.currentStroke = null;
  }

  setDrawingZ(z) {
    const val = Number(z);
    if (!Number.isFinite(val)) return;
    this.drawingZ = val;
    this.boardGroup.position.z = val - 0.0008;
    this.draw();
  }

  setLineWidthMm(mm) {
    const val = Math.max(0.8, Math.min(10.0, Number(mm) || 2.5));
    this.lineWidthMm = val;
    this.currentStroke = null;
    if (this.tipMesh) {
      const s = 0.55 + val * 0.22;
      this.tipMesh.scale.set(s, s, s);
    }
    this.draw();
  }

  setColor(name) {
    if (!(name in TRAIL_COLORS)) return;
    this.colorName = name;
    this.currentStroke = null;
    const hex = TRAIL_COLORS[name];
    if (this.penNibMat) this.penNibMat.color.setHex(hex);
    if (this.isDrawingNow) this.tipMat.color.setHex(hex);
    this.draw();
  }

  setExclusionRects(rects) {
    for (const child of [...this.exclusionGroup.children]) {
      this.exclusionGroup.remove(child);
      child.geometry?.dispose();
      child.material?.dispose();
    }
    this.excludeRects = (rects || []).map((r) => ({
      x_min: Math.min(r.x_min, r.x_max),
      x_max: Math.max(r.x_min, r.x_max),
      y_min: Math.min(r.y_min, r.y_max),
      y_max: Math.max(r.y_min, r.y_max),
    })).filter((r) => (r.x_max - r.x_min) > 0.002 && (r.y_max - r.y_min) > 0.002);

    for (const r of this.excludeRects) {
      const rx = r.x_max - r.x_min;
      const ry = r.y_max - r.y_min;
      const rcx = 0.5 * (r.x_min + r.x_max);
      const rcy = 0.5 * (r.y_min + r.y_max);

      // Translucent red forbidden zone overlay on the 3D board
      const fillMesh = new THREE.Mesh(
        new THREE.PlaneGeometry(rx, ry),
        new THREE.MeshBasicMaterial({
          color: 0xff3b30,
          transparent: true,
          opacity: 0.24,
          side: THREE.DoubleSide,
          depthWrite: false,
        }),
      );
      fillMesh.position.set(rcx, rcy, 0.0009);
      this.exclusionGroup.add(fillMesh);

      // Crisp border + diagonal 'X' hazard cross
      const pts = [
        new THREE.Vector3(r.x_min, r.y_min, 0.0011), new THREE.Vector3(r.x_max, r.y_min, 0.0011),
        new THREE.Vector3(r.x_max, r.y_min, 0.0011), new THREE.Vector3(r.x_max, r.y_max, 0.0011),
        new THREE.Vector3(r.x_max, r.y_max, 0.0011), new THREE.Vector3(r.x_min, r.y_max, 0.0011),
        new THREE.Vector3(r.x_min, r.y_max, 0.0011), new THREE.Vector3(r.x_min, r.y_min, 0.0011),
        new THREE.Vector3(r.x_min, r.y_min, 0.0011), new THREE.Vector3(r.x_max, r.y_max, 0.0011),
        new THREE.Vector3(r.x_max, r.y_min, 0.0011), new THREE.Vector3(r.x_min, r.y_max, 0.0011),
      ];
      const outline = new THREE.LineSegments(
        new THREE.BufferGeometry().setFromPoints(pts),
        new THREE.LineBasicMaterial({ color: 0xff5a52, transparent: true, opacity: 0.9 }),
      );
      this.exclusionGroup.add(outline);
    }
    this.draw();
  }

  _isInsideExclusion(x, y) {
    for (const r of this.excludeRects) {
      if (x > r.x_min + 0.0004 && x < r.x_max - 0.0004 && y > r.y_min + 0.0004 && y < r.y_max - 0.0004) {
        return true;
      }
    }
    return false;
  }

  _segmentCrossesExclusion(p0, p1) {
    for (const r of this.excludeRects) {
      const pieces = subtractRectFromSegment([p0.x, p0.y], [p1.x, p1.y], r);
      if (pieces.length !== 1 || Math.hypot(pieces[0][0][0] - p0.x, pieces[0][0][1] - p0.y) > 1e-5
          || Math.hypot(pieces[0][1][0] - p1.x, pieces[0][1][1] - p1.y) > 1e-5) {
        return true;
      }
    }
    return false;
  }

  clear() {
    for (const st of this.strokes) {
      this.strokesGroup.remove(st.mesh);
      st.mesh.geometry.dispose();
      st.mesh.material.dispose();
    }
    this.strokes = [];
    this.currentStroke = null;
    this.settledFrames = 0;
    this.draw();
  }

  _rebuildStrokeMesh(stroke) {
    const oldGeo = stroke.mesh.geometry;
    stroke.mesh.geometry = buildStrokeTubeGeometry(stroke.points, stroke.radius, 6);
    oldGeo.dispose();
  }

  _startStroke(pt) {
    const colorHex = TRAIL_COLORS[this.colorName] ?? TRAIL_COLORS.cyan;
    const radius = (this.lineWidthMm * 0.001) * 0.5;
    const geo = buildStrokeTubeGeometry([pt.clone()], radius, 6);
    const mat = new THREE.MeshBasicMaterial({ color: colorHex });
    const mesh = new THREE.Mesh(geo, mat);
    mesh.frustumCulled = false;
    this.strokesGroup.add(mesh);
    const stroke = { points: [pt.clone()], mesh, radius };
    this.strokes.push(stroke);
    this.currentStroke = stroke;
  }

  _appendPoint(pt) {
    if (!this.currentStroke) {
      this._startStroke(pt);
      return;
    }
    const pts = this.currentStroke.points;
    const prev = pts[pts.length - 1];
    const dist = pt.distanceTo(prev);
    if (dist >= this.jumpSplit) {
      this._startStroke(pt);
      return;
    }
    if (dist < this.minStep) return;
    pts.push(pt.clone());
    this._rebuildStrokeMesh(this.currentStroke);
  }

  _finishCurrentStroke(trimExitTail = false) {
    if (!this.currentStroke) return;
    const pts = this.currentStroke.points;
    if (trimExitTail && pts.length > 4) {
      pts.pop();
    }
    // Trim 1-2 initial approach-hook points if they make a sharp angle (>50 deg) with the main tangent
    for (let k = 0; k < 2 && pts.length > 8; k++) {
      const v0 = new THREE.Vector3().subVectors(pts[1], pts[0]);
      const v1 = new THREE.Vector3().subVectors(pts[4], pts[1]);
      if (v0.lengthSq() > 1e-10 && v1.lengthSq() > 1e-10) {
        v0.normalize();
        v1.normalize();
        if (v0.dot(v1) < 0.64) {
          pts.shift();
          continue;
        }
      }
      break;
    }
    // If stroke is a closed shape whose end returned within 14mm of start (arc > 40mm), close seamlessly
    // ONLY when that closing segment does NOT cross any exclusion zone!
    if (pts.length > 10) {
      let arcLen = 0;
      for (let i = 1; i < pts.length; i++) arcLen += pts[i].distanceTo(pts[i - 1]);
      const lastPt = pts[pts.length - 1];
      const gap = pts[0].distanceTo(lastPt);
      if (arcLen > 0.04 && gap > 0.0003 && gap < 0.014 && !this._segmentCrossesExclusion(lastPt, pts[0])) {
        pts.push(pts[0].clone());
      }
    }
    this._rebuildStrokeMesh(this.currentStroke);
    this.currentStroke = null;
  }

  update() {
    if (!this.robot?.links?.end_effector_link) return;
    let p;
    if (this.penTipNode) {
      this.robot.root.updateWorldMatrix(true, true);
      p = new THREE.Vector3().setFromMatrixPosition(this.penTipNode.matrixWorld);
      this.robot.root.worldToLocal(p);
    } else {
      p = this.robot.linkPosition('end_effector_link');
    }
    this.lastTip.copy(p);
    this.tipMesh.position.copy(p);

    const inBox = (
      p.x >= BOUNDS.x_min && p.x <= BOUNDS.x_max
      && p.y >= BOUNDS.y_min && p.y <= BOUNDS.y_max
      && p.z >= BOUNDS.z_min && p.z <= BOUNDS.z_max
    );
    this.outOfBounds = !inBox;
    this.boxMat.color.setHex(this.outOfBounds ? 0xff3b30 : 0x33d977);

    const inExcl = this._isInsideExclusion(p.x, p.y);
    this.inExclusionNow = inExcl;

    const dz = this.prevZ === null ? 0 : (p.z - this.prevZ);
    this.prevZ = p.z;
    const nearPlane = p.z <= this.drawingZ + this.zTolerance;
    const verticallySteady = Math.abs(dz) <= this.maxVerticalStep;

    let drawing = false;
    if (!this.enabled || inExcl) {
      // Hard cut: never draw inside an exclusion zone; resume only after exiting!
      this._finishCurrentStroke(false);
      this.settledFrames = 0;
      drawing = false;
    } else if (this.alwaysDraw) {
      // 사용자가 '공중에서도 궤적 남기기'를 직접 켠 경우, 공중 이동 포함 모든 구간에 궤적을 남긴다.
      drawing = true;
    } else if (this.penSignal !== null) {
      // 컨트롤러가 "그리는 구간"이라고 알려 준 때만 그린다. 공중 이동·접근·복귀에서는 선을 남기지 않는다.
      drawing = this.penSignal;
      if (!drawing) this._finishCurrentStroke(false);
    } else if (nearPlane && verticallySteady) {
      this.settledFrames += 1;
      drawing = this.settledFrames >= 4;
    } else {
      this._finishCurrentStroke(dz > this.maxVerticalStep);
      this.settledFrames = 0;
      drawing = false;
    }

    this.isDrawingNow = drawing;

    const activeHex = TRAIL_COLORS[this.colorName] ?? TRAIL_COLORS.cyan;
    if (this.outOfBounds || inExcl) {
      this.tipMat.color.setHex(0xff5a52);
    } else if (drawing) {
      this.tipMat.color.setHex(activeHex);
    } else {
      this.tipMat.color.setHex(0x88f5a8);
    }

    if (drawing) {
      const drawPt = (this.alwaysDraw || this.penSignal !== null) ? p : new THREE.Vector3(p.x, p.y, this.drawingZ + 0.0005);
      this._appendPoint(drawPt);
    }

    if (this.onTipUpdate) this.onTipUpdate(p, this.outOfBounds, this.isDrawingNow, this.strokes.length, inExcl);
  }
}
