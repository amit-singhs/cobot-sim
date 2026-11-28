import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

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
export const BACKDROPS = {
  green: '#00b140',   // chroma-key green (default for camera tracking)
  blue: '#0047bb',    // chroma-key blue
  gray: '#6f767d',
  black: '#101214',
  white: '#f4f5f6',
};

const STUDIO_BACKDROP = '#a3a9af';

export function buildEnvironment(renderer, scene, mats) {
  const pmrem = new THREE.PMREMGenerator(renderer);
  scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.035).texture;
  scene.environmentIntensity = 0.8;
  const studioFog = new THREE.Fog(STUDIO_BACKDROP, 4.0, 11);
  scene.fog = studioFog;

  // Backdrop dome: one uniform colour, no gradients or bright patches
  const domeMat = new THREE.MeshBasicMaterial({ color: STUDIO_BACKDROP, side: THREE.BackSide, fog: false, toneMapped: false });
  const dome = new THREE.Mesh(new THREE.SphereGeometry(14, 48, 24), domeMat);
  dome.position.y = 1.5;
  scene.add(dome);
  scene.background = new THREE.Color(STUDIO_BACKDROP);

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
  const edgeMat = new THREE.MeshStandardMaterial({ color: 0x8b9096, roughness: 0.5 });
  const edge = new THREE.Mesh(new THREE.BoxGeometry(2.6, 0.006, 0.042), edgeMat);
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

  const flatMat = new THREE.MeshBasicMaterial({ color: STUDIO_BACKDROP, toneMapped: false, fog: false });

  /**
   * 'studio'   : realistic lab look
   * 'tracking' : flat, evenly lit, single-colour backdrop + table (chroma-key style),
   *              no shadows or fog — easy for OpenCV & co. to segment the arm.
   */
  function setMode(mode, backdropName = 'green') {
    const tracking = mode === 'tracking';
    const bd = new THREE.Color(tracking ? (BACKDROPS[backdropName] || backdropName) : STUDIO_BACKDROP);
    domeMat.color.copy(bd);
    scene.background = bd.clone();
    scene.fog = tracking ? null : studioFog;
    scene.environmentIntensity = tracking ? 0.45 : 0.8;

    // In tracking mode the bench is drawn flat in exactly the backdrop colour (unlit, not tone-mapped),
    // so table and background form one uniform chroma surface behind the arm.
    flatMat.color.copy(bd);
    bench.material = tracking ? flatMat : benchMat;
    workMat.visible = !tracking;
    edge.visible = !tracking;

    key.castShadow = !tracking;
    key.intensity = tracking ? 1.4 : 2.7;
    hemi.intensity = tracking ? 1.6 : 0.35;
    hemi.color.set(tracking ? 0xffffff : 0xf3f6ff);
    hemi.groundColor.set(tracking ? 0xdddddd : 0x8a8478);
    rim.intensity = tracking ? 0.4 : 1.1;
    fill.intensity = tracking ? 1.0 : 0.35;
    if (tracking) grid.visible = false;
  }

  return { world, grid, key, setMode };
}
