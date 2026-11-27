import * as THREE from 'three';

/** Procedural noise texture used to break up perfectly uniform surfaces. */
function noiseTexture(size, base, amp, scale = 1) {
  const c = document.createElement('canvas');
  c.width = c.height = size;
  const g = c.getContext('2d');
  const img = g.createImageData(size, size);
  for (let i = 0; i < size * size; i++) {
    const v = base + (Math.random() - 0.5) * amp;
    img.data[i * 4] = img.data[i * 4 + 1] = img.data[i * 4 + 2] = Math.max(0, Math.min(255, v));
    img.data[i * 4 + 3] = 255;
  }
  g.putImageData(img, 0, 0);
  // soft blotches for a painted / cast finish
  for (let k = 0; k < 40 * scale; k++) {
    const x = Math.random() * size, y = Math.random() * size, r = (0.05 + Math.random() * 0.2) * size;
    const grd = g.createRadialGradient(x, y, 0, x, y, r);
    const d = (Math.random() - 0.5) * amp * 0.6;
    grd.addColorStop(0, `rgba(${base + d},${base + d},${base + d},0.25)`);
    grd.addColorStop(1, `rgba(${base},${base},${base},0)`);
    g.fillStyle = grd;
    g.fillRect(0, 0, size, size);
  }
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  t.colorSpace = THREE.NoColorSpace;
  return t;
}

/** Brushed-metal streak texture (for anodised aluminium parts). */
function brushedTexture(size = 512) {
  const c = document.createElement('canvas');
  c.width = c.height = size;
  const g = c.getContext('2d');
  g.fillStyle = 'rgb(128,128,128)';
  g.fillRect(0, 0, size, size);
  for (let i = 0; i < 2600; i++) {
    const y = Math.random() * size;
    const v = 100 + Math.random() * 60;
    g.strokeStyle = `rgba(${v},${v},${v},0.35)`;
    g.lineWidth = Math.random() * 1.2;
    g.beginPath();
    g.moveTo(0, y);
    g.lineTo(size, y + (Math.random() - 0.5) * 2);
    g.stroke();
  }
  const t = new THREE.CanvasTexture(c);
  t.wrapS = t.wrapT = THREE.RepeatWrapping;
  return t;
}

export function createMaterials() {
  const paintRough = noiseTexture(256, 120, 26);
  paintRough.repeat.set(2, 2);
  const brushed = brushedTexture();

  const body = new THREE.MeshPhysicalMaterial({
    color: 0xeeeeeb, roughness: 0.34, roughnessMap: paintRough, metalness: 0.0,
    clearcoat: 0.55, clearcoatRoughness: 0.18, sheen: 0.15, sheenRoughness: 0.6, sheenColor: 0xffffff,
  });
  const housing = new THREE.MeshPhysicalMaterial({
    color: 0x2a2d32, roughness: 0.46, roughnessMap: paintRough, metalness: 0.08,
    clearcoat: 0.35, clearcoatRoughness: 0.35,
  });
  const seam = new THREE.MeshStandardMaterial({ color: 0x15171a, roughness: 0.7, metalness: 0.2 });
  const accent = new THREE.MeshPhysicalMaterial({
    color: 0x0e9aa7, roughness: 0.22, metalness: 0.0, clearcoat: 1.0, clearcoatRoughness: 0.06,
  });
  const aluminium = new THREE.MeshPhysicalMaterial({
    color: 0xc9ccd0, metalness: 1.0, roughness: 0.3, roughnessMap: brushed,
    anisotropy: 0.6, clearcoat: 0.2, clearcoatRoughness: 0.3,
  });
  const darkMetal = new THREE.MeshPhysicalMaterial({ color: 0x3a3d42, metalness: 0.85, roughness: 0.38 });
  const steel = new THREE.MeshStandardMaterial({ color: 0x9a9da2, metalness: 1.0, roughness: 0.22 });
  const rubber = new THREE.MeshStandardMaterial({ color: 0x141517, roughness: 0.9, metalness: 0.0 });
  const blackPlastic = new THREE.MeshPhysicalMaterial({ color: 0x1f2124, roughness: 0.55, clearcoat: 0.2, clearcoatRoughness: 0.5 });
  const ledRing = new THREE.MeshStandardMaterial({ color: 0x2ad17a, emissive: 0x2ad17a, emissiveIntensity: 1.2, roughness: 0.4 });

  return { body, housing, seam, accent, aluminium, darkMetal, steel, rubber, blackPlastic, ledRing, noiseTexture };
}
