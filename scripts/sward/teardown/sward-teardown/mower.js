// The original mower's geometry: the parts of mower_assembly.blend, decimated and Draco-compressed (export_glb.py),
// painted in the site's Slate Blue scheme. update(state) poses them from kin.js and fades every part but the one in
// focus. The model is glTF, so its frame is three's: x forward, y up, z = -(Blender y).
import * as THREE from 'three';
import {DRACOLoader} from 'three/addons/loaders/DRACOLoader.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import GLB from './sward.glb';
import {offsetOf, PARTS} from './kin.js';

// the Slate Blue scheme of scripts/airaj/palettes_extra.json, the same colours the site's renders use
const PAINT = {
  ShellPaint: {color: '#6E83A0', roughness: 0.42, metalness: 0, clearcoat: 0.25, clearcoatRoughness: 0.5},
  PodLight: {color: '#6E83A0', roughness: 0.42},
  MidBody: {color: '#2A3038', roughness: 0.5},
  ChassisBlack: {color: '#1E2227', roughness: 0.62},
  Rubber: {color: '#17191c', roughness: 0.92},
  WheelHub: {color: '#3a4048', roughness: 0.45, metalness: 0.35},
  CyanRing: {color: '#00C4EC', roughness: 0.3, emissive: '#00C4EC', emissiveIntensity: 0.85},
  StopButton: {color: '#D3262B', roughness: 0.35},
  DisplayGlass: {color: '#0c0e11', roughness: 0.12, clearcoat: 1},
  SensorGlass: {color: '#0e1216', roughness: 0.1, clearcoat: 1},
  LEDLens: {color: '#eef3f8', roughness: 0.2, emissive: '#eef3f8', emissiveIntensity: 0.25},
  SlotInner: {color: '#0d0f12', roughness: 0.8},
};
const MM = 0.001;

export async function loadMower(base = '') {
  const url = GLB.startsWith('url:') ? base + GLB.slice(4) : GLB;
  const draco = new DRACOLoader().setDecoderPath(base);
  const gltf = await new GLTFLoader().setDRACOLoader(draco).loadAsync(url);
  draco.dispose();
  const root = gltf.scene;

  // one material per (part, paint), so a part can fade without touching its neighbours
  const objs = {};
  const partOf = {};
  for (const p of PARTS) for (const n of Object.keys(p.objects)) partOf[n] = p.id;
  const mats = Object.fromEntries(PARTS.map((p) => [p.id, []]));
  root.traverse((o) => {
    if (partOf[o.name]) objs[o.name] = o;
  });
  for (const [name, o] of Object.entries(objs)) {
    const id = partOf[name];
    o.userData.home = o.position.clone();
    o.traverse((m) => {
      if (!m.isMesh) return;
      m.castShadow = true;
      m.receiveShadow = false; // VSM self-shadowing turns a caster that also receives black
      const key = m.material?.name?.replace(/\.\d+$/, '');
      const mat = new THREE.MeshPhysicalMaterial({...(PAINT[key] || {color: '#555', roughness: 0.6}), envMapIntensity: 0.55});
      mat.userData.base = {emissive: mat.emissiveIntensity};
      mat.name = key;
      m.material = mat;
      mats[id].push(mat);
    });
  }

  // part sizes and anchors, measured once from the geometry in its assembled pose (mm)
  root.updateMatrixWorld(true);
  const info = {};
  const all = new THREE.Box3();
  for (const p of PARTS) {
    const box = new THREE.Box3();
    for (const n of Object.keys(p.objects)) box.expandByObject(objs[n]);
    all.union(box);
    const s = box.getSize(new THREE.Vector3());
    // the part's footprint: length along x, width across (z), height (y)
    info[p.id] = {box, size: [s.x / MM, s.z / MM, s.y / MM].map(Math.round), anchor: box.getCenter(new THREE.Vector3())};
  }
  const s = all.getSize(new THREE.Vector3());
  const overall = [s.x / MM, s.z / MM, s.y / MM].map(Math.round);

  // rule 7: at full explode no part's box may cut into another's. Report it on the console if a travel is too short.
  const off1 = offsetOf(1);
  // a part made of two mirrored objects moves apart, so each object is tested on its own
  const moved = PARTS.flatMap((p) => Object.keys(p.objects).map((n) => {
    const o = off1[n];
    return {id: p.id, n, box: new THREE.Box3().setFromObject(objs[n]).translate(new THREE.Vector3(o[0] * MM, o[2] * MM, -o[1] * MM))};
  }));
  for (let i = 0; i < moved.length; i++)
    for (let j = i + 1; j < moved.length; j++) {
      const a = moved[i];
      const b = moved[j];
      if (a.id !== b.id && a.box.intersectsBox(b.box)) console.warn(`exploded overlap: ${a.n} / ${b.n}`);
    }

  const fade = {};
  for (const p of PARTS) fade[p.id] = 1;
  // st: {e, focus (part id or null)}; dt only smooths the fades
  const update = (st, dt = 1) => {
    const off = offsetOf(st.e);
    for (const [name, o] of Object.entries(objs)) {
      const v = off[name];
      o.position.set(o.userData.home.x + v[0] * MM, o.userData.home.y + v[2] * MM, o.userData.home.z - v[1] * MM);
    }
    const k = 1 - Math.exp(-dt / 0.22);
    for (const p of PARTS) {
      const want = !st.focus || st.focus === p.id ? 1 : 0.13;
      fade[p.id] += (want - fade[p.id]) * k;
      const a = fade[p.id];
      for (const m of mats[p.id]) {
        const ghost = a < 0.995;
        if (m.transparent !== ghost) {
          m.transparent = ghost;
          m.needsUpdate = true;
        }
        m.opacity = a;
        m.depthWrite = a > 0.5;
        if (m.userData.base.emissive) m.emissiveIntensity = m.userData.base.emissive * (0.6 + 0.4 * a);
      }
      for (const n of Object.keys(p.objects)) objs[n].traverse((m) => m.isMesh && (m.castShadow = a > 0.5));
    }
  };
  // a part's label anchor in the world as posed now: the top centre of its first object
  const anchorOf = (id) => {
    const n = Object.keys(PARTS.find((x) => x.id === id).objects)[0];
    const b = new THREE.Box3().setFromObject(objs[n]);
    const c = b.getCenter(new THREE.Vector3());
    return c.setY(b.max.y);
  };
  return {root, objs, info, overall, update, anchorOf, fade};
}
