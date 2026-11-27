import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';

function roundedCylinder(d, h) {
  const r = d / 2, f = Math.min(0.003, r * 0.3);
  const pts = [new THREE.Vector2(0, -h / 2)];
  for (let i = 0; i <= 6; i++) { const a = -Math.PI / 2 + (i / 6) * Math.PI / 2; pts.push(new THREE.Vector2(r - f + f * Math.cos(a), -h / 2 + f + f * Math.sin(a))); }
  for (let i = 0; i <= 6; i++) { const a = (i / 6) * Math.PI / 2; pts.push(new THREE.Vector2(r - f + f * Math.cos(a), h / 2 - f + f * Math.sin(a))); }
  pts.push(new THREE.Vector2(0, h / 2));
  const g = new THREE.LatheGeometry(pts, 64);
  g.rotateX(Math.PI / 2);
  g.computeVertexNormals();
  return g;
}

/** Keeps three.js meshes in sync with the simulator's scene objects. */
export class SceneObjects {
  constructor(parent) {
    this.parent = parent;
    this.meshes = new Map();
  }

  sync(objects) {
    const seen = new Set();
    for (const ob of objects) {
      seen.add(ob.id);
      let m = this.meshes.get(ob.id);
      const key = ob.shape + ob.size.join(',') + ob.color;
      if (m && m.userData.key !== key) { this.parent.remove(m); m.geometry.dispose(); m = null; }
      if (!m) {
        const geo = ob.shape === 'cylinder'
          ? roundedCylinder(ob.size[0], ob.size[2])
          : new RoundedBoxGeometry(ob.size[0], ob.size[1], ob.size[2], 4, Math.min(0.003, ob.size[0] * 0.08));
        const mat = new THREE.MeshPhysicalMaterial({ color: ob.color, roughness: 0.42, clearcoat: 0.35, clearcoatRoughness: 0.35 });
        m = new THREE.Mesh(geo, mat);
        m.castShadow = true;
        m.receiveShadow = true;
        m.userData.key = key;
        this.parent.add(m);
        this.meshes.set(ob.id, m);
      }
      m.position.set(ob.p[0], ob.p[1], ob.p[2]);
      m.quaternion.set(ob.q[0], ob.q[1], ob.q[2], ob.q[3]);
    }
    for (const [id, m] of this.meshes) {
      if (!seen.has(id)) { this.parent.remove(m); m.geometry.dispose(); this.meshes.delete(id); }
    }
  }
}
