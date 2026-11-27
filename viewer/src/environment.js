import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

function gradientBackground() {
  const c = document.createElement('canvas');
  c.width = 16; c.height = 512;
  const g = c.getContext('2d');
  const grd = g.createLinearGradient(0, 0, 0, 512);
  grd.addColorStop(0.0, '#c9d2d9');
  grd.addColorStop(0.45, '#e3e7ea');
  grd.addColorStop(0.62, '#eef0f1');
  grd.addColorStop(1.0, '#d8dcdf');
  g.fillStyle = grd;
  g.fillRect(0, 0, 16, 512);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

function feltTexture(size = 512) {
  const c = document.createElement('canvas');
  c.width = c.height = size;
  const g = c.getContext('2d');
  g.fillStyle = '#7f7f7f';
  g.fillRect(0, 0, size, size);
  const img = g.getImageData(0, 0, size, size);
  for (let i = 0; i < size * size; i++) {
    const v = 127 + (Math.random() - 0.5) * 70;
    img.data[i * 4] = img.data[i * 4 + 1] = img.data[i * 4 + 2] = v;
  }
  g.putImageData(img, 0, 0);
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  return t;
}

function gridTexture() {
  // faint printed grid on the work mat (5 cm cells) — handy for judging positions
  const size = 1024;
  const c = document.createElement('canvas');
  c.width = c.height = size;
  const g = c.getContext('2d');
  g.fillStyle = '#ffffff';
  g.fillRect(0, 0, size, size);
  g.strokeStyle = 'rgba(0,0,0,0.10)';
  g.lineWidth = 2;
  const cells = 20;
  for (let i = 0; i <= cells; i++) {
    const p = (i / cells) * size;
    g.beginPath(); g.moveTo(p, 0); g.lineTo(p, size); g.stroke();
    g.beginPath(); g.moveTo(0, p); g.lineTo(size, p); g.stroke();
  }
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
}

/**
 * Lab bench scene. Everything inside `world` uses the robot's Z-up frame
 * (metres); the table top / work mat surface is z = 0.
 */
export function buildEnvironment(renderer, scene, mats) {
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.035).texture;
  scene.environmentIntensity = 0.8;
  scene.background = gradientBackground();
  scene.fog = new THREE.Fog(0xe4e8eb, 4.0, 11);

  // Backdrop dome (gives every pixel real depth so screen-space AO behaves)
  const domeGeo = new THREE.SphereGeometry(14, 48, 24);
  const cols = [];
  const pos = domeGeo.attributes.position;
  const top = new THREE.Color('#c3ccd4'), mid = new THREE.Color('#e6e9ec'), low = new THREE.Color('#d3d7da');
  for (let i = 0; i < pos.count; i++) {
    const h = pos.getY(i) / 14;
    const c = h > 0.05 ? mid.clone().lerp(top, Math.min(1, (h - 0.05) * 1.6)) : mid.clone().lerp(low, Math.min(1, (0.05 - h) * 3));
    cols.push(c.r, c.g, c.b);
  }
  domeGeo.setAttribute('color', new THREE.Float32BufferAttribute(cols, 3));
  const dome = new THREE.Mesh(domeGeo, new THREE.MeshBasicMaterial({ vertexColors: true, side: THREE.BackSide, fog: false, toneMapped: false }));
  dome.position.y = 1.5;
  scene.add(dome);

  const world = new THREE.Group();
  world.rotation.x = -Math.PI / 2; // robot Z-up -> three.js Y-up
  scene.add(world);

  // Bench top (light laminate)
  const benchMat = new THREE.MeshPhysicalMaterial({
    color: 0xdedcd7, roughness: 0.42, roughnessMap: mats.noiseTexture(256, 128, 30), clearcoat: 0.25, clearcoatRoughness: 0.5,
  });
  const bench = new THREE.Mesh(new THREE.BoxGeometry(2.6, 1.5, 0.04), benchMat);
  bench.position.set(-0.25, 0.05, -0.003 - 0.02);
  bench.receiveShadow = true;
  world.add(bench);
  // bench front edge band
  const edge = new THREE.Mesh(new THREE.BoxGeometry(2.6, 0.006, 0.042), new THREE.MeshStandardMaterial({ color: 0x8b9096, roughness: 0.5 }));
  edge.position.set(-0.25, 0.05 + 0.75, -0.003 - 0.02);
  world.add(edge);

  // Work mat (dark grey felt, like the photo) — top at z = 0
  const felt = feltTexture();
  felt.repeat.set(6, 5);
  const matMat = new THREE.MeshPhysicalMaterial({
    color: 0x45494f, roughness: 0.95, roughnessMap: felt, bumpMap: felt, bumpScale: 0.6, sheen: 0.4, sheenRoughness: 0.9, sheenColor: 0x9aa0a6,
  });
  const workMat = new THREE.Mesh(new THREE.BoxGeometry(1.1, 0.95, 0.003), matMat);
  workMat.position.set(-0.3, 0.02, -0.0015);
  workMat.receiveShadow = true;
  world.add(workMat);

  // Printed grid on the mat (toggleable)
  const grid = new THREE.Mesh(
    new THREE.PlaneGeometry(1.0, 1.0),
    new THREE.MeshBasicMaterial({ map: gridTexture(), transparent: true, opacity: 1.0, blending: THREE.MultiplyBlending, premultipliedAlpha: true, depthWrite: false }),
  );
  grid.position.set(-0.3, 0.02, 0.0004);
  grid.renderOrder = 1;
  grid.visible = false;
  world.add(grid);

  // A monitor edge and a parts bin in the background to give the scene scale
  const bin = new THREE.Mesh(new THREE.BoxGeometry(0.28, 0.2, 0.1), new THREE.MeshPhysicalMaterial({ color: 0x24548f, roughness: 0.55, clearcoat: 0.3 }));
  bin.position.set(-1.05, 0.5, 0.05);
  bin.castShadow = bin.receiveShadow = true;
  world.add(bin);
  const binInner = new THREE.Mesh(new THREE.BoxGeometry(0.26, 0.18, 0.095), new THREE.MeshStandardMaterial({ color: 0x1b3e6a, roughness: 0.7 }));
  binInner.position.set(-1.05, 0.5, 0.055);
  world.add(binInner);

  const monitor = new THREE.Group();
  const screen = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.5, 0.32), new THREE.MeshPhysicalMaterial({ color: 0x15171a, roughness: 0.25, clearcoat: 1 }));
  screen.position.set(0, 0, 0.34);
  const stand = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.18, 24), mats.aluminium);
  stand.rotation.x = Math.PI / 2;
  stand.position.set(0.03, 0, 0.12);
  const foot = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.2, 0.01), mats.aluminium);
  foot.position.set(0.03, 0, 0.005);
  monitor.add(screen, stand, foot);
  monitor.traverse((o) => { o.castShadow = true; o.receiveShadow = true; });
  monitor.position.set(0.32, 0.62, 0);
  monitor.rotation.z = -1.35;
  world.add(monitor);

  // Lights
  const hemi = new THREE.HemisphereLight(0xf3f6ff, 0x8a8478, 0.35);
  scene.add(hemi);

  const key = new THREE.DirectionalLight(0xfff4e8, 2.7);
  key.position.set(-1.1, 2.4, 1.6);
  key.target.position.set(-0.25, 0, 0);
  key.castShadow = true;
  key.shadow.mapSize.set(4096, 4096);
  key.shadow.camera.left = -1.3; key.shadow.camera.right = 1.3;
  key.shadow.camera.top = 1.3; key.shadow.camera.bottom = -1.3;
  key.shadow.camera.near = 0.5; key.shadow.camera.far = 6;
  key.shadow.bias = -0.00015;
  key.shadow.normalBias = 0.012;
  key.shadow.radius = 5;
  key.shadow.blurSamples = 16;
  scene.add(key, key.target);

  const rim = new THREE.DirectionalLight(0xdde8ff, 1.1);
  rim.position.set(1.2, 1.6, -1.8);
  scene.add(rim);

  const fill = new THREE.DirectionalLight(0xffffff, 0.35);
  fill.position.set(1.5, 0.6, 1.2);
  scene.add(fill);

  return { world, grid, key };
}
