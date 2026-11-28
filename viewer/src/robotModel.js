/**
 * Procedural, physically based model of a UR5e-class cobot with a Robotiq
 * 2F-85-style gripper.
 *
 * Every link is modelled in its own Denavit–Hartenberg frame, and the frame
 * matrices come straight from the simulator's forward kinematics, so what you
 * see is exactly what the controller computes.
 */
import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { fkFrames, tToArray16, ROBOT_MODEL } from '../../core/src/index.js';

const SEG = 72;

/* ---------------------------------------------------------------- profiles */

function arc(pts, cx, cy, r, a0, a1, steps) {
  for (let i = 0; i <= steps; i++) {
    const a = a0 + (a1 - a0) * (i / steps);
    pts.push(new THREE.Vector2(cx + r * Math.cos(a), cy + r * Math.sin(a)));
  }
}

/** Lathe profile of a cylinder with filleted edges, centred on y = 0. */
function roundedCylGeo(r, h, f = 0.006, segs = SEG) {
  f = Math.min(f, r * 0.5, h * 0.5);
  const pts = [new THREE.Vector2(0, -h / 2)];
  arc(pts, r - f, -h / 2 + f, f, -Math.PI / 2, 0, 6);
  arc(pts, r - f, h / 2 - f, f, 0, Math.PI / 2, 6);
  pts.push(new THREE.Vector2(0, h / 2));
  const g = new THREE.LatheGeometry(pts, segs);
  g.computeVertexNormals();
  return g;
}

/** Tube that flares smoothly into the joint hubs at both ends (y from 0 to len). */
function flaredTubeGeo(r, rEnd, len, flare) {
  const pts = [new THREE.Vector2(0, 0), new THREE.Vector2(rEnd, 0)];
  const n = 14;
  for (let i = 1; i <= n; i++) {
    const s = i / n;
    const k = 0.5 - 0.5 * Math.cos(Math.PI * s);
    pts.push(new THREE.Vector2(rEnd + (r - rEnd) * k, flare * s));
  }
  for (let i = 0; i <= n; i++) {
    const s = i / n;
    const k = 0.5 - 0.5 * Math.cos(Math.PI * s);
    pts.push(new THREE.Vector2(r + (rEnd - r) * k, len - flare + flare * s));
  }
  pts.push(new THREE.Vector2(0, len));
  const g = new THREE.LatheGeometry(pts, SEG);
  g.computeVertexNormals();
  return g;
}

/** Slightly domed end cap, built facing +y with its base at y = 0. */
function capGeo(rc, tc, dome) {
  const pts = [new THREE.Vector2(0, tc + dome)];
  for (let i = 1; i <= 10; i++) {
    const s = i / 10;
    pts.push(new THREE.Vector2((rc - 0.004) * s, tc + dome * (1 - s * s)));
  }
  arc(pts, rc - 0.004, tc - 0.004, 0.004, Math.PI / 2, 0, 6);
  pts.push(new THREE.Vector2(rc, 0));
  pts.push(new THREE.Vector2(0, 0));
  pts.reverse();
  const g = new THREE.LatheGeometry(pts, SEG);
  g.computeVertexNormals();
  return g;
}

function mesh(geo, mat) {
  const m = new THREE.Mesh(geo, mat);
  m.castShadow = true;
  m.receiveShadow = true;
  return m;
}

/** Orient a +y-built geometry along an axis. */
function along(geo, axis) {
  if (axis === 'z') geo.rotateX(Math.PI / 2);
  else if (axis === '-z') geo.rotateX(-Math.PI / 2);
  else if (axis === 'x') geo.rotateZ(-Math.PI / 2);
  return geo;
}

/** Cylinder along an axis spanning [a, b] on that axis, positioned at the other two coordinates. */
function cyl(axis, r, a, b, mat, f = 0.006, at = [0, 0]) {
  const g = along(roundedCylGeo(r, Math.abs(b - a), f), axis);
  const m = mesh(g, mat);
  const c = (a + b) / 2;
  if (axis === 'z') m.position.set(at[0], at[1], c);
  else if (axis === 'x') m.position.set(c, at[0], at[1]);
  else m.position.set(at[0], c, at[1]);
  return m;
}

/* ------------------------------------------------------------------ model */

export class RobotModel {
  constructor(mats) {
    this.m = mats;
    this.root = new THREE.Group();
    this.root.name = 'cobot';
    this.frames = [];
    for (let i = 0; i <= 6; i++) {
      const g = new THREE.Group();
      g.matrixAutoUpdate = false;
      this.frames.push(g);
      this.root.add(g);
    }
    this.caps = [];
    this.build();
    this.setJoints([0, -Math.PI / 2, Math.PI / 2, -Math.PI / 2, -Math.PI / 2, 0]);
    this.setGripper(0.085);
  }

  /** Dark actuator housing along local z with an accent cap at one end. */
  jointHousing(parent, { r, z0, z1, capSide, at = [0, 0] }) {
    const { housing, seam, accent } = this.m;
    parent.add(cyl('z', r, z0, z1, housing, 0.007, at));
    // fine seam rings near both ends (bearing covers)
    parent.add(cyl('z', r + 0.0008, z0 + 0.012, z0 + 0.0135, seam, 0.0003, at));
    parent.add(cyl('z', r + 0.0008, z1 - 0.0135, z1 - 0.012, seam, 0.0003, at));
    if (capSide) {
      const zFace = capSide < 0 ? z0 : z1;
      const ring = cyl('z', r - 0.004, zFace - capSide * 0.0005, zFace + capSide * 0.0025, seam, 0.0005, at);
      parent.add(ring);
      const g = capGeo(r - 0.0065, 0.008, 0.003);
      along(g, capSide < 0 ? '-z' : 'z');
      // each cap gets its own material so it can become a per-joint tracking marker
      const cap = mesh(g, accent.clone());
      cap.position.set(at[0], at[1], zFace + capSide * 0.0018);
      parent.add(cap);
      this.caps.push(cap);
    }
  }

  build() {
    const { body, housing, seam, aluminium, darkMetal, steel, rubber, blackPlastic } = this.m;
    const F = this.frames;
    const d = ROBOT_MODEL.dh.d;

    /* ---------- frame 0: base (fixed) */
    const plate = mesh(new RoundedBoxGeometry(0.21, 0.21, 0.012, 3, 0.004), blackPlastic);
    plate.position.set(0, 0, 0.006);
    F[0].add(plate);
    for (const [x, y] of [[0.085, 0.085], [-0.085, 0.085], [0.085, -0.085], [-0.085, -0.085]]) {
      const bolt = cyl('z', 0.0065, 0.012, 0.0175, steel, 0.0015, [x, y]);
      F[0].add(bolt);
      const hex = cyl('z', 0.0028, 0.0172, 0.0178, rubber, 0.0002, [x, y]);
      F[0].add(hex);
    }
    F[0].add(cyl('z', 0.09, 0.012, 0.024, darkMetal, 0.004));
    F[0].add(cyl('z', 0.0755, 0.022, 0.088, body, 0.01));
    F[0].add(cyl('z', 0.0768, 0.086, 0.099, housing, 0.003));
    F[0].add(cyl('z', 0.0772, 0.0905, 0.092, seam, 0.0005));

    /* ---------- frame 1: shoulder (rotates with base joint). y1 = up, z1 = shoulder axis */
    const colTop = 0.0;
    F[1].add(cyl('y', 0.0755, -(d[0] - 0.099), colTop - 0.03, body, 0.004));
    this.jointHousing(F[1], { r: 0.0755, z0: -0.068, z1: 0.076, capSide: -1 });

    /* ---------- frame 2: upper arm. x2 along the link (shoulder at x = 0.425), lateral z = 0.138 */
    const L1 = -ROBOT_MODEL.dh.a[1];
    const lat2 = 0.138;
    F[2].add(cyl('z', 0.0755, 0.0775, 0.199, body, 0.012, [L1, 0]));
    const ua = along(flaredTubeGeo(0.0535, 0.064, L1 - 0.06, 0.06), 'x');
    const uaMesh = mesh(ua, body);
    uaMesh.position.set(0.03, 0, lat2);
    F[2].add(uaMesh);
    this.jointHousing(F[2], { r: 0.0635, z0: 0.074, z1: 0.196, capSide: 1 });

    /* ---------- frame 3: forearm. x3 along the link (elbow at x = 0.3922), lateral z ≈ 0.007 */
    const L2 = -ROBOT_MODEL.dh.a[2];
    const lat3 = 0.007;
    F[3].add(cyl('z', 0.062, -0.052, 0.071, body, 0.012, [L2, 0]));
    const fa = along(flaredTubeGeo(0.0405, 0.05, L2 - 0.05, 0.07), 'x');
    const faMesh = mesh(fa, body);
    faMesh.position.set(0.025, 0, lat3);
    F[3].add(faMesh);
    this.jointHousing(F[3], { r: 0.0455, z0: -0.047, z1: 0.079, capSide: -1 });

    /* ---------- frame 4: wrist 1 output -> wrist 2 housing (axis z4). y4 points along the wrist-1 axis */
    F[4].add(cyl('y', 0.0405, -0.058, -0.03, body, 0.004));
    this.jointHousing(F[4], { r: 0.0455, z0: -0.051, z1: 0.054, capSide: -1 });

    /* ---------- frame 5: wrist 2 output -> wrist 3 housing (axis z5 = tool axis). y5 points back to wrist 2 */
    F[5].add(cyl('y', 0.0405, 0.026, d[4] - 0.054, body, 0.004));
    this.jointHousing(F[5], { r: 0.0455, z0: -0.05, z1: d[5] - 0.0145, capSide: -1 });

    /* ---------- frame 6: tool flange + gripper */
    F[6].add(cyl('z', 0.0315, -0.0148, 0.0005, steel, 0.0015));
    for (let i = 0; i < 6; i++) {
      const a = (i / 6) * Math.PI * 2;
      F[6].add(cyl('z', 0.0028, -0.0004, 0.0012, rubber, 0.0003, [0.025 * Math.cos(a), 0.025 * Math.sin(a)]));
    }
    // coupling + gripper chassis
    F[6].add(cyl('z', 0.0375, 0.0, 0.011, blackPlastic, 0.003));
    F[6].add(cyl('z', 0.0395, 0.011, 0.022, aluminium, 0.002));
    const chassis = mesh(new RoundedBoxGeometry(0.066, 0.084, 0.066, 4, 0.008), blackPlastic);
    chassis.position.set(0, 0, 0.054);
    F[6].add(chassis);
    for (const sx of [-1, 1]) {
      const side = mesh(new RoundedBoxGeometry(0.004, 0.09, 0.058, 2, 0.0018), aluminium);
      side.position.set(sx * 0.0345, 0, 0.056);
      F[6].add(side);
      for (const [y, z] of [[0.033, 0.034], [-0.033, 0.034], [0.033, 0.076], [-0.033, 0.076]]) {
        const s = mesh(new THREE.CylinderGeometry(0.0022, 0.0022, 0.0012, 16), steel);
        s.rotation.z = Math.PI / 2;
        s.position.set(sx * 0.0372, y, z);
        F[6].add(s);
      }
    }
    // status LED band (like the Robotiq ring indicator)
    const led = mesh(new RoundedBoxGeometry(0.067, 0.03, 0.003, 2, 0.001), this.m.ledRing);
    led.position.set(0, 0, 0.0235);
    led.castShadow = false;
    F[6].add(led);
    this.led = led;

    this.fingers = [];
    for (const s of [1, -1]) {
      const g = { s, links: [], finger: new THREE.Group() };
      for (const x of [-0.019, 0.019]) {
        for (const off of [0, 1]) {
          const link = mesh(new RoundedBoxGeometry(0.0055, 0.012, 0.057, 2, 0.002), aluminium);
          link.userData = { x, off };
          g.links.push(link);
          F[6].add(link);
        }
      }
      const fb = mesh(new RoundedBoxGeometry(0.044, 0.016, 0.05, 3, 0.003), aluminium);
      fb.position.set(0, s * 0.005, 0.022);
      g.finger.add(fb);
      const pad = mesh(new RoundedBoxGeometry(0.024, 0.006, 0.04, 2, 0.0015), rubber);
      pad.position.set(0, -s * 0.0055, 0.03);
      g.finger.add(pad);
      // pad grip ridges
      for (let k = 0; k < 6; k++) {
        const rib = mesh(new THREE.BoxGeometry(0.022, 0.0012, 0.0018), rubber);
        rib.position.set(0, -s * 0.009, 0.014 + k * 0.0065);
        g.finger.add(rib);
      }
      F[6].add(g.finger);
      this.fingers.push(g);
    }
  }

  setJoints(q) {
    const frames = fkFrames(q);
    for (let i = 0; i <= 6; i++) {
      this.frames[i].matrix.fromArray(tToArray16(frames[i]));
      this.frames[i].matrixWorldNeedsUpdate = true;
    }
  }

  /** Parallel-linkage finger kinematics of a 2F-85: pads stay parallel, fingertips follow an arc. */
  setGripper(width) {
    const L = 0.057, pivotY = 0.0125, pivotZ = 0.087;
    for (const g of this.fingers) {
      const s = g.s;
      const sinPhi = Math.max(-0.2, Math.min(0.95, (width / 2 + 0.009 - pivotY) / L));
      const phi = Math.asin(sinPhi);
      const ay = s * (pivotY + L * sinPhi);
      const az = pivotZ + L * Math.cos(phi);
      for (const link of g.links) {
        const yOff = link.userData.off ? s * 0.012 : 0;
        const zOff = link.userData.off ? -0.006 : 0;
        link.position.set(link.userData.x, s * (pivotY + 0.5 * L * sinPhi) + yOff * 0.5, pivotZ + 0.5 * L * Math.cos(phi) + zOff);
        link.rotation.set(-s * phi, 0, 0);
      }
      g.finger.position.set(0, ay - s * 0.0005, az - 0.014);
    }
  }

  setAppearance({ accent, body }) {
    if (accent) {
      this.accent = accent;
      this.m.accent.color.set(accent);
      this.caps.forEach((c) => c.material.color.set(accent));
    }
    if (body) this.m.body.color.set(body);
  }

  /** Flat, unlit colour patches used as camera-tracking markers (hidden in the studio look). */
  buildMarkers() {
    const d = ROBOT_MODEL.dh.d;
    const L1 = -ROBOT_MODEL.dh.a[1];
    const flat = () => new THREE.MeshBasicMaterial({ color: 0xffffff, toneMapped: false });
    const disc = (r) => { const g = new THREE.CircleGeometry(r, 48); return g; };
    const band = (r, h) => { const g = new THREE.CylinderGeometry(r, r, h, 48, 1, true); g.rotateX(Math.PI / 2); return g; };
    const add = (frame, geo, pos) => {
      const m = new THREE.Mesh(geo, flat());
      m.position.set(pos[0], pos[1], pos[2]);
      m.visible = false;
      this.frames[frame].add(m);
      return m;
    };
    this.markerMeshes = [
      // shoulder axis: disc on the outer face of the upper-arm hub (front side)
      [add(2, disc(0.042), [L1, 0, 0.1995 + 0.0006])],
      // elbow axis: disc on the elbow cap (front side)
      [add(2, disc(0.04), [0, 0, 0.2105])],
      // wrist 1 axis passes through the wrist-2 housing centre: band around that housing
      [add(4, band(0.0462, 0.03), [0, 0, 0])],
      // wrist 2 axis passes through the wrist-3 housing centre: band around it
      [add(5, band(0.0462, 0.03), [0, 0, 0])],
      // tool: band around the gripper coupling
      [add(6, band(0.0402, 0.016), [0, 0, 0.014])],
    ];
    // make the front disc double-sided so it shows whichever way the frame faces
    this.markerMeshes.flat().forEach((m) => { m.material.side = THREE.DoubleSide; });
  }

  /**
   * Camera-tracking finish: matte, evenly coloured surfaces (no glossy highlights that
   * break colour thresholds) and, optionally, a distinct colour per joint cap.
   * Marker order: shoulder, elbow, wrist 1, wrist 2, tool.
   */
  setTracking(on, markerColors) {
    if (!this.markerMeshes) this.buildMarkers();
    const show = !!(on && markerColors);
    this.markerMeshes.forEach((ms, i) => ms.forEach((m) => {
      m.visible = show;
      if (show) m.material.color.set(markerColors[i]);
    }));
    this.caps.forEach((c) => {
      const mat = c.material;
      mat.roughness = on ? 0.65 : 0.22;
      mat.clearcoat = on ? 0 : 1;
    });
    const { body, housing } = this.m;
    body.clearcoat = on ? 0.05 : 0.55;
    body.sheen = on ? 0 : 0.15;
    housing.clearcoat = on ? 0 : 0.35;
  }

  setStatusLight(kind) {
    const c = { ok: 0x2ad17a, busy: 0x2f8cff, warn: 0xffb000, off: 0x30343a }[kind] || 0x2ad17a;
    this.m.ledRing.color.setHex(c);
    this.m.ledRing.emissive.setHex(c);
    this.m.ledRing.emissiveIntensity = kind === 'off' ? 0 : 1.3;
  }
}
