// The studio: the site's pale grey, a soft key light with a shadow on an invisible floor, a room environment for
// the reflections. frame(state, cam) poses the mower and draws one frame; project() puts a world point on screen.
import * as THREE from 'three';
import {RoomEnvironment} from 'three/addons/environments/RoomEnvironment.js';

export const BG = '#F4F5F7';

export function createStage(canvas, mower) {
  const renderer = new THREE.WebGLRenderer({canvas, antialias: true, alpha: false, powerPreference: 'high-performance'});
  renderer.toneMapping = THREE.NeutralToneMapping;
  renderer.toneMappingExposure = 1.0;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.setClearColor(BG, 1);

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(BG);
  const pm = new THREE.PMREMGenerator(renderer);
  scene.environment = pm.fromScene(new RoomEnvironment(), 0.03).texture;
  scene.environmentIntensity = 0.9;
  pm.dispose();

  const camera = new THREE.PerspectiveCamera(28, 16 / 10, 0.05, 30);
  const key = new THREE.DirectionalLight('#ffffff', 2.2);
  key.position.set(1.2, 3.2, 1.6);
  key.castShadow = true;
  Object.assign(key.shadow.camera, {left: -1.1, right: 1.1, top: 1.1, bottom: -1.1, near: 0.5, far: 7});
  key.shadow.mapSize.set(2048, 2048);
  key.shadow.radius = 14;
  key.shadow.blurSamples = 20;
  key.shadow.bias = -0.0004;
  scene.add(key, key.target);
  scene.add(new THREE.HemisphereLight('#ffffff', '#dfe3ea', 0.55));

  const floor = new THREE.Mesh(
    new THREE.PlaneGeometry(12, 12),
    new THREE.ShadowMaterial({color: '#3a4250', opacity: 0.22, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -4}),
  );
  floor.rotation.x = -Math.PI / 2;
  floor.receiveShadow = true;
  scene.add(floor);
  scene.add(mower.root);

  const size = {w: 1, h: 1};
  const resize = (w, h, pr) => {
    size.w = w;
    size.h = h;
    renderer.setPixelRatio(pr);
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  };
  // cam: {tx, ty, tz (m), az, el (radians: az 0 looks at the nose, +90 at the left side), d (m), sx, sy (px shift)}
  const frame = (st, cam, dt) => {
    mower.update(st, dt);
    camera.position.set(
      cam.tx + cam.d * Math.cos(cam.el) * Math.cos(cam.az),
      cam.ty + cam.d * Math.sin(cam.el),
      cam.tz - cam.d * Math.cos(cam.el) * Math.sin(cam.az),
    );
    camera.lookAt(cam.tx, cam.ty, cam.tz);
    camera.setViewOffset(size.w, size.h, -(cam.sx || 0), -(cam.sy || 0), size.w, size.h);
    camera.updateMatrixWorld();
    renderer.render(scene, camera);
  };
  const pv = new THREE.Vector3();
  const project = (v) => {
    pv.copy(v).project(camera);
    return [(pv.x * 0.5 + 0.5) * size.w, (-pv.y * 0.5 + 0.5) * size.h, pv.z < 1];
  };
  const setShadow = (n) => {
    key.shadow.mapSize.set(n, n);
    key.shadow.map?.dispose();
    key.shadow.map = null;
  };
  return {renderer, scene, camera, frame, project, resize, size, setShadow};
}
