import * as THREE from "./vendor/three.module.min.js";

const D2R = Math.PI / 180;

function makeFmTexture() {
  const c = document.createElement("canvas");
  c.width = 256;
  c.height = 256;
  const g = c.getContext("2d");
  g.fillStyle = "#ff4d1c";
  g.beginPath();
  g.arc(128, 128, 122, 0, Math.PI * 2);
  g.fill();
  g.fillStyle = "#fffefb";
  g.font = "700 112px sans-serif";
  g.textAlign = "center";
  g.textBaseline = "middle";
  g.fillText("FM", 128, 136);
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return tex;
}

function makeWood() {
  const c = document.createElement("canvas");
  c.width = 512;
  c.height = 512;
  const g = c.getContext("2d");
  g.fillStyle = "#e7d4b6";
  g.fillRect(0, 0, 512, 512);
  for (let i = 0; i < 28; i++) {
    const y = (i / 28) * 512 + 6;
    g.strokeStyle = `rgba(110, 74, 36, ${0.05 + (i % 3) * 0.03})`;
    g.lineWidth = i % 4 === 0 ? 2 : 1;
    g.beginPath();
    g.moveTo(0, y);
    g.bezierCurveTo(140, y + 8, 320, y - 10, 512, y + 4);
    g.stroke();
  }
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(1.4, 1.1);
  return tex;
}

function makeShade() {
  const c = document.createElement("canvas");
  c.width = 256;
  c.height = 256;
  const g = c.getContext("2d");
  const grd = g.createRadialGradient(128, 128, 28, 128, 128, 122);
  grd.addColorStop(0, "rgba(40, 30, 20, 0.22)");
  grd.addColorStop(1, "rgba(40, 30, 20, 0)");
  g.fillStyle = grd;
  g.fillRect(0, 0, 256, 256);
  return new THREE.CanvasTexture(c);
}

export function createScene(viewport) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.setClearColor(0xf4f1eb);
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.08;
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  viewport.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(32, 1, 0.05, 20);
  const look = new THREE.Vector3(0, 0.32, 0);

  const hemi = new THREE.HemisphereLight(0xfff8f2, 0xd9d0c4, 0.72);
  scene.add(hemi);
  const amb = new THREE.AmbientLight(0xffffff, 0.28);
  scene.add(amb);
  const key = new THREE.DirectionalLight(0xfff5ee, 2.35);
  key.position.set(1.1, 2.2, 0.8);
  key.castShadow = true;
  key.shadow.mapSize.set(2048, 2048);
  key.shadow.camera.near = 0.2;
  key.shadow.camera.far = 5;
  key.shadow.camera.left = -0.8;
  key.shadow.camera.right = 0.8;
  key.shadow.camera.top = 0.9;
  key.shadow.camera.bottom = -0.5;
  key.shadow.bias = -0.00025;
  key.shadow.normalBias = 0.02;
  scene.add(key);
  const fill = new THREE.DirectionalLight(0xd7e4ff, 0.45);
  fill.position.set(-1.2, 0.8, -0.6);
  scene.add(fill);

  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(40, 40),
    new THREE.ShadowMaterial({ opacity: 0.28 })
  );
  ground.rotation.x = -Math.PI / 2;
  ground.position.y = 0;
  ground.receiveShadow = true;
  scene.add(ground);

  const shade = new THREE.Mesh(
    new THREE.CircleGeometry(0.2, 48),
    new THREE.MeshBasicMaterial({ map: makeShade(), transparent: true, depthWrite: false })
  );
  shade.rotation.x = -Math.PI / 2;
  shade.position.y = 0.0015;
  scene.add(shade);

  const body = new THREE.MeshStandardMaterial({ color: 0x2a2a2a, roughness: 0.62, metalness: 0.08 });
  const bodyDark = new THREE.MeshStandardMaterial({ color: 0x171717, roughness: 0.55, metalness: 0.12 });
  const orange = new THREE.MeshStandardMaterial({
    color: 0xff4f1f,
    roughness: 0.4,
    metalness: 0.06,
    emissive: 0x4a1608,
    emissiveIntensity: 0.22,
  });
  const metal = new THREE.MeshStandardMaterial({ color: 0xc5c8ce, roughness: 0.32, metalness: 0.72 });
  const padMat = new THREE.MeshStandardMaterial({ color: 0xff8a5c, roughness: 0.55, metalness: 0.02 });
  const fmMat = new THREE.MeshStandardMaterial({
    map: makeFmTexture(),
    roughness: 0.45,
    metalness: 0.04,
  });
  const woodMat = new THREE.MeshStandardMaterial({ map: makeWood(), roughness: 0.82, metalness: 0 });

  function part(geom, mat) {
    const m = new THREE.Mesh(geom, mat);
    m.castShadow = true;
    m.receiveShadow = true;
    return m;
  }
  function box(w, h, d, mat) {
    return part(new THREE.BoxGeometry(w, h, d), mat);
  }
  function zCyl(r, h, mat, seg = 40) {
    const m = part(new THREE.CylinderGeometry(r, r, h, seg), mat);
    m.rotation.x = Math.PI / 2;
    return m;
  }

  const rig = new THREE.Group();
  rig.rotation.x = -Math.PI / 2;
  scene.add(rig);

  const plank = box(0.32, 0.24, 0.016, woodMat);
  plank.position.z = 0.008;
  rig.add(plank);

  const drum = zCyl(0.072, 0.056, bodyDark, 64);
  drum.position.z = 0.044;
  rig.add(drum);
  const band = zCyl(0.076, 0.008, orange, 64);
  band.position.z = 0.064;
  rig.add(band);
  const capTop = zCyl(0.064, 0.007, body, 64);
  capTop.position.z = 0.074;
  rig.add(capTop);

  const badge = part(new THREE.CircleGeometry(0.016, 32), fmMat);
  badge.position.set(0.073, 0, 0.046);
  badge.rotation.y = Math.PI / 2;
  rig.add(badge);

  const j1 = new THREE.Group();
  j1.position.z = 0.08;
  rig.add(j1);

  const turn = zCyl(0.05, 0.01, body, 48);
  turn.position.z = 0.006;
  j1.add(turn);
  const yoke = box(0.07, 0.03, 0.055, body);
  yoke.position.z = 0.04;
  j1.add(yoke);
  const cheekL = box(0.05, 0.008, 0.04, bodyDark);
  cheekL.position.set(0, 0.016, 0.055);
  j1.add(cheekL);
  const cheekR = box(0.05, 0.008, 0.04, bodyDark);
  cheekR.position.set(0, -0.016, 0.055);
  j1.add(cheekR);

  const j2 = new THREE.Group();
  j2.position.z = 0.09;
  j1.add(j2);
  addHinge(j2, -1, false);

  const upper = box(0.044, 0.032, 0.15, body);
  upper.position.z = 0.09;
  j2.add(upper);
  const shell = box(0.036, 0.007, 0.096, orange);
  shell.position.set(0, -0.0175, 0.09);
  j2.add(shell);
  const armBadge = part(new THREE.CircleGeometry(0.011, 28), fmMat);
  armBadge.scale.set(0.82, 1.28, 1);
  armBadge.position.set(0, -0.0214, 0.09);
  armBadge.rotation.x = Math.PI / 2;
  j2.add(armBadge);

  const j3 = new THREE.Group();
  j3.position.z = 0.175;
  j2.add(j3);
  addHinge(j3, -1, false);

  const fore = box(0.038, 0.028, 0.1, body);
  fore.position.z = 0.055;
  j3.add(fore);
  const foreShell = box(0.03, 0.006, 0.05, orange);
  foreShell.position.set(0, -0.015, 0.05);
  j3.add(foreShell);

  const j4 = new THREE.Group();
  j4.position.z = 0.115;
  j3.add(j4);
  addHinge(j4, -1, true);

  const wrist = box(0.042, 0.034, 0.048, body);
  wrist.position.z = 0.03;
  j4.add(wrist);

  const j5 = new THREE.Group();
  j5.position.z = 0.06;
  j4.add(j5);
  const yawPin = part(new THREE.CylinderGeometry(0.01, 0.01, 0.046, 20), metal);
  yawPin.rotation.z = Math.PI / 2;
  j5.add(yawPin);
  const yawBody = box(0.036, 0.032, 0.028, bodyDark);
  yawBody.position.z = 0.014;
  j5.add(yawBody);

  const j6 = new THREE.Group();
  j6.position.z = 0.024;
  j5.add(j6);
  const roll = zCyl(0.016, 0.01, body, 28);
  roll.position.z = 0.004;
  j6.add(roll);
  const gear = part(new THREE.CylinderGeometry(0.014, 0.014, 0.005, 24), metal);
  gear.position.set(0.02, 0, 0.008);
  gear.rotation.z = Math.PI / 2;
  j6.add(gear);
  const palm = box(0.04, 0.02, 0.022, body);
  palm.position.z = 0.016;
  j6.add(palm);

  const jawL = makeJaw(1);
  const jawR = makeJaw(-1);
  j6.add(jawL, jawR);
  const aim = part(new THREE.SphereGeometry(0.0035, 16, 12), orange);
  aim.position.z = 0.064;
  aim.castShadow = false;
  j6.add(aim);

  function addHinge(parent, side, pancake) {
    const pin = part(new THREE.CylinderGeometry(0.011, 0.011, 0.05, 20), metal);
    parent.add(pin);
    const cap = part(new THREE.CylinderGeometry(0.02, 0.02, 0.006, 32), orange);
    cap.position.y = side * 0.024;
    parent.add(cap);
    const face = part(new THREE.CircleGeometry(0.015, 28), fmMat);
    face.position.y = side * 0.0274;
    face.rotation.x = side < 0 ? Math.PI / 2 : -Math.PI / 2;
    parent.add(face);
    const len = pancake ? 0.02 : 0.036;
    const housing = part(new THREE.CylinderGeometry(0.022, 0.022, 0.014, 28), bodyDark);
    housing.position.y = -side * 0.026;
    parent.add(housing);
    const motor = box(0.042, len, 0.042, body);
    motor.position.y = -side * (0.026 + 0.007 + len / 2);
    parent.add(motor);
  }

  function makeJaw(sign) {
    const g = new THREE.Group();
    const finger = box(0.014, 0.008, 0.062, body);
    finger.position.set(0, sign * 0.004, 0.042);
    g.add(finger);
    const pad = box(0.012, 0.0035, 0.022, padMat);
    pad.position.set(0, sign * 0.0018, 0.062);
    g.add(pad);
    for (let k = 0; k < 3; k++) {
      const tooth = box(0.008, 0.0016, 0.003, bodyDark);
      tooth.position.set(0, sign * 0.001, 0.056 + k * 0.006);
      g.add(tooth);
    }
    return g;
  }

  let yaw = 0.72;
  let pitch = 0.38;
  let dist = 1.18;
  let yawT = yaw;
  let pitchT = pitch;
  let distT = dist;
  const reduce = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const damp = reduce ? 1 : 0.16;

  function placeCamera() {
    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);
    camera.position.set(
      look.x + dist * cp * Math.sin(yaw),
      look.y + dist * sp,
      look.z + dist * cp * Math.cos(yaw)
    );
    camera.lookAt(look);
  }

  function resize() {
    const w = viewport.clientWidth || 1;
    const h = viewport.clientHeight || 1;
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h, false);
  }
  resize();
  const ro = new ResizeObserver(resize);
  ro.observe(viewport);

  const canvas = renderer.domElement;
  canvas.style.touchAction = "none";
  let dragging = false;
  let lx = 0;
  let ly = 0;
  canvas.addEventListener("pointerdown", (e) => {
    dragging = true;
    lx = e.clientX;
    ly = e.clientY;
    canvas.setPointerCapture(e.pointerId);
    viewport.dispatchEvent(new CustomEvent("fm-drag"));
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!dragging) return;
    const dx = e.clientX - lx;
    const dy = e.clientY - ly;
    lx = e.clientX;
    ly = e.clientY;
    yawT -= dx * 0.005;
    pitchT = Math.min(1.2, Math.max(0.12, pitchT + dy * 0.0035));
  });
  function endDrag() {
    dragging = false;
  }
  canvas.addEventListener("pointerup", endDrag);
  canvas.addEventListener("pointercancel", endDrag);
  canvas.addEventListener(
    "wheel",
    (e) => {
      e.preventDefault();
      distT = Math.min(2.6, Math.max(0.55, distT * (e.deltaY > 0 ? 1.06 : 0.94)));
    },
    { passive: false }
  );

  function resetView() {
    yawT = 0.72;
    pitchT = 0.38;
    distT = 1.18;
  }

  function setPose(deg, gripMm) {
    j1.rotation.z = deg[0] * D2R;
    j2.rotation.y = deg[1] * D2R;
    j3.rotation.y = deg[2] * D2R;
    j4.rotation.y = deg[3] * D2R;
    j5.rotation.x = deg[4] * D2R;
    j6.rotation.z = deg[5] * D2R;
    const half = Math.max(0.005, gripMm / 2000);
    jawL.position.y = half;
    jawR.position.y = -half;
  }

  function render() {
    yaw += (yawT - yaw) * damp;
    pitch += (pitchT - pitch) * damp;
    dist += (distT - dist) * damp;
    placeCamera();
    renderer.render(scene, camera);
  }

  setPose([0, 0, 0, 0, 0, 0], 36);
  placeCamera();
  render();

  return { setPose, render, resetView, canvas };
}
