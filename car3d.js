/* 3D car for the Garage tab. car.glb is a clean model of the owner's 1996 Mustang Cobra, built from measurements of
   their photo scan (inches, front toward +x, ground at y = 0). Materials are set here by name so the paint colour,
   lamps and glass can change live. It shows what the box knows: engine running (light idle shake, one rock at
   start-up), wheels turning with road speed, lamps, window glass position, and body lean from the G meter. */
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {MeshoptDecoder} from 'three/addons/libs/meshopt_decoder.module.js';

export function carView({canvas, wrap, state: S, paint = '#07080a', url = 'car.glb', onReady, onFrame, dpr = 2}) {
  const renderer = new THREE.WebGLRenderer({canvas, antialias: true, alpha: true, powerPreference: 'high-performance'});
  renderer.setPixelRatio(Math.min(dpr, devicePixelRatio));
  renderer.localClippingEnabled = true;
  renderer.toneMapping = THREE.ACESFilmicToneMapping; renderer.toneMappingExposure = 1.05;
  const scene = new THREE.Scene();

  /* photo studio: dark room, one long softbox overhead, strip lights down both sides, soft fill front and back */
  { const st = new THREE.Scene(); st.background = new THREE.Color(0x07080a);
    const box = (w, h, x, y, z, k, tint = 0xffffff) => { const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), new THREE.MeshBasicMaterial({color: new THREE.Color(tint).multiplyScalar(k), side: THREE.DoubleSide}));
      m.position.set(x, y, z); m.lookAt(0, 0, 0); st.add(m); };
    const floor = new THREE.Mesh(new THREE.CircleGeometry(60, 40), new THREE.MeshBasicMaterial({color: 0x15171b})); floor.rotation.x = -Math.PI / 2; floor.position.y = -4; st.add(floor);
    const wall = new THREE.Mesh(new THREE.CylinderGeometry(40, 40, 7, 48, 1, true), new THREE.MeshBasicMaterial({color: 0x23272e, side: THREE.BackSide})); wall.position.y = -.5; st.add(wall);
    box(26, 5.5, 0, 15, 0, 7); box(24, 1.5, 0, 9, 14, 9); box(24, 1.5, 0, 9, -14, 9);
    box(20, 1.1, 0, 3.4, 20, 4, 0xdfe9ff); box(20, 1.1, 0, 3.4, -20, 4, 0xdfe9ff);
    box(9, 3, 22, 7, 0, 5); box(9, 3, -22, 7, 0, 5, 0xfff0e0);
    const pm = new THREE.PMREMGenerator(renderer); scene.environment = pm.fromScene(st, .008).texture; }

  const cam = new THREE.PerspectiveCamera(26, 2, 5, 3000);
  const ctl = new OrbitControls(cam, canvas);
  ctl.target.set(0, 21, 0); ctl.enablePan = false; ctl.enableZoom = false; ctl.enableDamping = true; ctl.rotateSpeed = .7;
  ctl.minPolarAngle = .5; ctl.maxPolarAngle = 1.5; ctl.autoRotate = true; ctl.autoRotateSpeed = .5;
  let idleAt = 0;
  ctl.addEventListener('start', () => { ctl.autoRotate = false; idleAt = 0; });
  ctl.addEventListener('end', () => { idleAt = performance.now() + 12000; });
  const key = new THREE.DirectionalLight(0xffffff, .9); key.position.set(80, 260, 160); scene.add(key);

  /* ---------- materials ---------- */
  const std = o => new THREE.MeshStandardMaterial(o), phy = o => new THREE.MeshPhysicalMaterial(o), DS = THREE.DoubleSide;
  const paintM = phy({color: paint, metalness: 0, roughness: .32, clearcoat: 1, clearcoatRoughness: .02, envMapIntensity: 1.1});
  const lampM = (c, e, o = {}) => std({color: c, emissive: e, emissiveIntensity: 0, roughness: .12, ...o});
  const M = {
    paint: paintM,
    glossblack: phy({color: 0x050506, roughness: .3, clearcoat: 1, clearcoatRoughness: .04}),
    gap: std({color: 0x010101, roughness: 1, envMapIntensity: 0}),
    under: std({color: 0x060606, roughness: 1, envMapIntensity: .15, side: DS}),
    trim: std({color: 0x050506, roughness: .5, envMapIntensity: .28, side: DS}),
    dark: std({color: 0x040405, roughness: .8, envMapIntensity: .15, side: DS}),
    mesh: std({color: 0x16181b, roughness: .5, metalness: .6, side: DS}),
    chrome: std({color: 0xf2f4f6, metalness: 1, roughness: .12, side: DS}),
    chromeD: std({color: 0x3a3d42, metalness: .9, roughness: .3, side: DS}),
    reflector: std({color: 0xdfe5ea, metalness: .95, roughness: .16, side: DS, emissive: 0xfff1d6, emissiveIntensity: 0, envMapIntensity: 1.5}),
    lens: phy({color: 0xffffff, transparent: true, opacity: .16, roughness: .03, clearcoat: 1, depthWrite: false}),
    lensC: phy({color: 0xf4ead8, transparent: true, opacity: .34, roughness: .12, clearcoat: 1, depthWrite: false}),
    amber: phy({color: 0xff8a10, transparent: true, opacity: .86, roughness: .1, clearcoat: 1, emissive: 0xff8a10, emissiveIntensity: .12}),
    tail: phy({color: 0xb00a10, roughness: .18, clearcoat: 1, clearcoatRoughness: .03, emissive: 0xff1208, emissiveIntensity: .1}),
    backup: phy({color: 0xd9d4d2, roughness: .15, clearcoat: 1}),
    fog: phy({side: DS, color: 0xe9edf0, metalness: .6, roughness: .12, clearcoat: 1, emissive: 0xfff4d8, emissiveIntensity: 0}),
    glass: phy({color: 0x0a0d10, transparent: true, opacity: .62, roughness: .02, metalness: 0, clearcoat: 1, clearcoatRoughness: 0, envMapIntensity: 1.2, side: DS, depthWrite: false}),
    plate: std({color: 0x17191d, roughness: .4}),
    seat: std({color: 0x4b4a48, roughness: .8, envMapIntensity: .8}), dash: std({color: 0x121314, roughness: .85, envMapIntensity: .5, side: DS}),
    tire: std({color: 0x0c0c0d, roughness: .82, envMapIntensity: .7, side: DS}),
    rim: std({color: 0xb0b4b9, metalness: .85, roughness: .3}), rimlip: std({color: 0xe8ebee, metalness: 1, roughness: .1, side: DS}),
    barrel: std({color: 0x4a4d52, metalness: .8, roughness: .4, side: DS}),
    rotor: std({color: 0x6a6d70, metalness: .8, roughness: .42, side: DS}), caliper: std({color: 0x24262a, metalness: .4, roughness: .5}),
  };
  /* honeycomb for the grille and hood vents */
  { const c = document.createElement('canvas'); c.width = 56; c.height = 97; const x = c.getContext('2d'); x.fillStyle = '#000'; x.fillRect(0, 0, 56, 97); x.strokeStyle = '#fff'; x.lineWidth = 9;
    const hex = (cx, cy) => { x.beginPath(); for (let i = 0; i < 7; i++) { const a = Math.PI / 6 + i * Math.PI / 3; x[i ? 'lineTo' : 'moveTo'](cx + 32.3 * Math.cos(a), cy + 32.3 * Math.sin(a)); } x.stroke(); };
    [[28, 0], [28, 97], [0, 48.5], [56, 48.5]].forEach(p => hex(...p));
    const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 4; M.mesh.map = t; M.mesh.color.set(0x3c4045); M.mesh.envMapIntensity = .7; }
  /* tail lamp lenses: ribbed, brighter lower band, dark at the edges */
  { const c = document.createElement('canvas'); c.width = 64; c.height = 256; const x = c.getContext('2d'); const g = x.createLinearGradient(0, 0, 0, 256);
    [[0, '#5a0508'], [.12, '#a80a10'], [.5, '#8c070c'], [.62, '#74060a'], [.66, '#e01a1e'], [.9, '#c20f14'], [1, '#6a0508']].forEach(s => g.addColorStop(...s)); x.fillStyle = g; x.fillRect(0, 0, 64, 256);
    x.fillStyle = 'rgba(0,0,0,.28)'; for (let i = 0; i < 256; i += 8) x.fillRect(0, i, 64, 3); x.fillStyle = 'rgba(255,120,110,.16)'; for (let i = 0; i < 64; i += 16) x.fillRect(i, 0, 6, 256);
    const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.wrapS = THREE.RepeatWrapping; t.anisotropy = 4; M.tail.map = t; M.tail.emissiveMap = t; M.tail.color.set(0xffffff); M.tail.emissive.set(0xff8070); }
  const sill = new THREE.Plane(new THREE.Vector3(0, 1, 0), -34.1), sillW = sill.clone();
  const paneM = M.glass.clone(); paneM.clippingPlanes = [sillW];

  const car = new THREE.Group(), body = new THREE.Group(); car.add(body); scene.add(car);
  const wheels = [], panes = {};
  const label = (draw, w, h, pos, rot, px = 40) => { const c = document.createElement('canvas'); c.width = w * px; c.height = h * px; draw(c.getContext('2d'), c.width, c.height);
    const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8;
    const m = new THREE.Mesh(new THREE.PlaneGeometry(w, h), std({map: t, transparent: true, metalness: .3, roughness: .3, polygonOffset: true, polygonOffsetFactor: -2})); m.position.set(...pos); m.rotation.set(...rot); body.add(m); };

  new GLTFLoader().setMeshoptDecoder(MeshoptDecoder).load(url, g => {
    g.scene.updateMatrixWorld(true);
    g.scene.traverse(o => { if (!o.isMesh) return; const n = o.material.name; o.material = M[n] || M.trim;
      if (n === 'tail') { const p = o.geometry.attributes.position, uv = new Float32Array(p.count * 2), v = new THREE.Vector3();
        for (let i = 0; i < p.count; i++) { v.fromBufferAttribute(p, i).applyMatrix4(o.matrixWorld); uv[2 * i] = (v.z + v.x) / 1.3; uv[2 * i + 1] = v.y > 24 && v.y < 34 ? (v.y - 26.8) / 6.6 : .25; }
        o.geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2)); }
      if (n === 'mesh') { const p = o.geometry.attributes.position, uv = new Float32Array(p.count * 2), v = new THREE.Vector3();   // flat projection: from the front for the grille, from above for the vents
        for (let i = 0; i < p.count; i++) { v.fromBufferAttribute(p, i).applyMatrix4(o.matrixWorld); const top = v.x < 62; uv[2 * i] = v.z / .62; uv[2 * i + 1] = (top ? v.x : v.y) / 1.07; }
        o.geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2)); }
      if (n === 'glass' || n.startsWith('lens')) o.renderOrder = 2; });
    [...g.scene.children].forEach(o => { const n = o.name;
      if (/^(wheel|brake)/.test(n)) { car.add(o); if (n.startsWith('wheel')) wheels.push(o); }
      else { body.add(o); if (/^glass[LR]$/.test(n)) { panes[n.slice(-1)] = o; o.userData.y = o.position.y; o.traverse(q => { if (q.isMesh) q.material = paneM; }); } } });
    wheels.forEach(w => { w.userData.q = w.quaternion.clone(); w.userData.s = w.position.z > 0 ? 1 : -1; });
    label((x, w, h) => { x.fillStyle = '#15171b'; x.fillRect(0, 0, w, h); x.strokeStyle = '#8b9097'; x.lineWidth = 6; x.strokeRect(6, 6, w - 12, h - 12);
      x.fillStyle = '#e9ecef'; x.font = 'italic 900 ' + h * .52 + 'px system-ui,Arial'; x.textAlign = 'center'; x.textBaseline = 'middle'; x.fillText('COBRA', w / 2, h * .54, w * .8); }, 11.6, 5.6, [-86.14, 29.2, 0], [0, -Math.PI / 2, 0]);
    label((x, w, h) => { x.fillStyle = '#eef1f4'; x.font = 'italic 900 ' + h * .95 + 'px system-ui,Arial'; x.textAlign = 'center'; x.textBaseline = 'middle'; x.fillText('SVT', w / 2, h * .55); }, 3.6, 1.35, [-86.12, 33.0, -11.6], [0, -Math.PI / 2 - .03, 0], 80);
    onReady && onReady(); size(); if (paused) draw(performance.now());
  }, undefined, e => { const m = wrap.querySelector('[data-c3msg]'); if (m) m.textContent = 'Could not load the car'; console.warn(e); });

  /* lamp glows: cheap additive sprites instead of bloom so the phone stays smooth */
  const rad = (stops, s = 128) => { const c = document.createElement('canvas'); c.width = c.height = s; const x = c.getContext('2d'), g = x.createRadialGradient(s / 2, s / 2, 0, s / 2, s / 2, s / 2);
    stops.forEach(([p, v]) => g.addColorStop(p, v)); x.fillStyle = g; x.fillRect(0, 0, s, s); return new THREE.CanvasTexture(c); };
  const gT = rad([[0, 'rgba(255,255,255,1)'], [.25, 'rgba(255,255,255,.35)'], [1, 'rgba(255,255,255,0)']]), glows = [];
  const glow = (kind, color, size_, x, y, z) => { const s = new THREE.Sprite(new THREE.SpriteMaterial({map: gT, color, blending: THREE.AdditiveBlending, depthWrite: false, transparent: true, opacity: 0})); s.scale.set(size_, size_, 1); s.position.set(x, y, z); s.userData.kind = kind; body.add(s); glows.push(s); };
  [-1, 1].forEach(s => { glow('park', 0xff9a30, 20, 78, 23.6, s * 32.5); glow('park', 0xff2412, 30, -86.5, 30, s * 23); glow('head', 0xfff2dc, 46, 87, 23.6, s * 20); });

  /* floor: tight contact shadow plus a soft pool of light */
  { const c = document.createElement('canvas'); c.width = 512; c.height = 256; const x = c.getContext('2d'); x.filter = 'blur(14px)'; x.fillStyle = 'rgba(0,0,0,.95)';
    const bx = (a, b, w, h) => { x.beginPath(); x.roundRect(a, b, w, h, 26); x.fill(); }; bx(76, 62, 360, 132); 
    if (!('filter' in x)) { const g = x.createRadialGradient(256, 128, 20, 256, 128, 200); }
    const sh = new THREE.Mesh(new THREE.PlaneGeometry(256, 128), new THREE.MeshBasicMaterial({map: new THREE.CanvasTexture(c), transparent: true, depthWrite: false})); sh.rotation.x = -Math.PI / 2; sh.position.y = .06; car.add(sh);
    const pool = new THREE.Mesh(new THREE.CircleGeometry(190, 64), new THREE.MeshBasicMaterial({map: rad([[0, 'rgba(150,170,200,.30)'], [.55, 'rgba(120,140,170,.10)'], [1, 'rgba(120,140,170,0)']], 256), transparent: true, depthWrite: false})); pool.rotation.x = -Math.PI / 2; pool.position.y = -.05; pool.renderOrder = -1; car.add(pool); }

  /* ---------- live state ---------- */
  const shown = {L: 0, R: 0}, st = {est: {L: 0, R: 0}, running: false, rpm: 0};
  let last = performance.now(), kick = 0, roll = 0, pitch = 0, spin = 0, park = 0, head = 0, paused = false;
  const qs = new THREE.Quaternion(), zAx = new THREE.Vector3(0, 0, 1);
  function draw(now) {
    const dt = Math.min(.1, (now - last) / 1000); last = now;
    for (const k of ['L', 'R']) { const dir = S.hold && S.hold[k]; if (dir) st.est[k] = Math.min(1, Math.max(0, st.est[k] - dir * dt / 3.5));
      const bx = k === 'L' ? S.wl : S.wr; if (bx != null) st.est[k] = bx / 100; shown[k] += (st.est[k] - shown[k]) * Math.min(1, dt * 10); if (panes[k]) panes[k].position.y = panes[k].userData.y - shown[k] * 14.5; }
    const rpm = S.rpm || 0, run = rpm > 350; if (run && !st.running) kick = 1; st.running = run; st.rpm = rpm; kick *= Math.exp(-dt * 2.2);
    const t = now / 1000, amp = run ? .0032 * Math.max(.2, 1 - (rpm - 700) / 3500) : 0;
    roll += (-(S.gx || 0) * .045 - roll) * Math.min(1, dt * 6); pitch += ((S.gy || 0) * .03 - pitch) * Math.min(1, dt * 6);
    body.rotation.set(roll + amp * (Math.sin(t * 71) + .5 * Math.sin(t * 113 + 1)) + kick * .02 * Math.sin(t * 16), 0, pitch + amp * .4 * Math.sin(t * 89));
    spin -= (S.mph || 0) * 17.6 / 12.62 * dt; qs.setFromAxisAngle(zAx, spin); wheels.forEach(w => { w.quaternion.copy(w.userData.q); w.quaternion.multiply(w.userData.s > 0 ? qs : qs.clone().invert()); });
    const e = Math.min(1, dt * 8); park += ((S.park || S.head ? 1 : 0) - park) * e; head += ((S.head ? 1 : 0) - head) * e;
    M.amber.emissiveIntensity = .12 + 1.6 * park; M.tail.emissiveIntensity = .1 + 1.5 * park; M.reflector.emissiveIntensity = 1.3 * head; M.fog.emissiveIntensity = head;
    const cd = cam.position.x / (cam.position.length() || 1); glows.forEach(g => { const f = Math.max(0, Math.sign(g.position.x) * cd * 1.3); g.material.opacity = Math.min(1, f) * (g.userData.kind === 'head' ? head * .8 : park * .6); });
    body.updateMatrixWorld(); sillW.copy(sill).applyMatrix4(body.matrixWorld);
    if (idleAt && now > idleAt) { ctl.autoRotate = true; idleAt = 0; }
    ctl.update(); onFrame && onFrame(st); renderer.render(scene, cam);
  }
  const VIEWS = {front34: [1, .30, .72], rear34: [-1, .34, .72], side: [0, .2, 1], front: [1, .2, .001], top: [.55, 1.4, .5]};
  let dist = 330;
  function size() { const w = wrap.clientWidth, h = wrap.clientHeight; if (!w || !h) return; renderer.setSize(w, h, false); cam.aspect = w / h;
    dist = Math.max(215, 418 / Math.min(2.2, cam.aspect)); if (!cam.userData.set) { cam.userData.set = 1; cam.position.set(...VIEWS.front34); } cam.position.sub(ctl.target).setLength(dist).add(ctl.target); cam.updateProjectionMatrix(); }
  let fly = null;
  function view(n) { const v = new THREE.Vector3(...VIEWS[n]).setLength(dist).add(ctl.target), a = cam.position.clone(); const t0 = performance.now(); ctl.autoRotate = false; idleAt = t0 + 12000;
    fly = now => { const u = Math.min(1, (now - t0) / 550), k = u * u * (3 - 2 * u); cam.position.lerpVectors(a, v, k).sub(ctl.target).setLength(dist).add(ctl.target); if (u >= 1) fly = null; }; }
  new ResizeObserver(size).observe(wrap); size();
  renderer.setAnimationLoop(now => { if (paused) return; if (wrap.offsetParent && !document.hidden) { if (fly) fly(now); draw(now); } else last = now; });
  const setPaint = c => { const my = c === 'mystic';   // Mystic: the '96-only colour-shift paint
    paintM.color.set(my ? '#2a1838' : c); paintM.metalness = my ? .75 : 0; paintM.iridescence = my ? 1 : 0; paintM.iridescenceIOR = 2.1; paintM.iridescenceThicknessRange = [380, 420]; paintM.needsUpdate = true; };
  return {setPaint, view, draw, size, cam, ctl, renderer, scene, M, st, pause: v => { paused = v; }};
}
