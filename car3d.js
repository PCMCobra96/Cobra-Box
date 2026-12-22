/* 3D car for the Garage tab. car.glb is a clean model of the owner's 1996 Mustang Cobra, built from measurements of
   their photo scan (inches, front toward +x, ground at y = 0). Materials are set here by name so the paint colour,
   lamps and glass can change live. It shows what the box knows: engine running (light idle shake, one rock at
   start-up), wheels turning with road speed, lamps, window glass position, and body lean from the G meter. */
import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {GLTFLoader} from 'three/addons/loaders/GLTFLoader.js';
import {MeshoptDecoder} from 'three/addons/libs/meshopt_decoder.module.js';

const FORD = 'M12 8.236C5.872 8.236.905 9.93.905 12.002S5.872 15.767 12 15.767c6.127 0 11.094-1.693 11.094-3.765 0-2.073-4.967-3.766-11.094-3.766zm-5.698 6.24c-.656.005-1.233-.4-1.3-1.101a1.415 1.415 0 0 1 .294-1.02c.195-.254.525-.465.804-.517.09-.017.213-.006.264.054.079.093.056.194-.023.234-.213.109-.47.295-.597.55a.675.675 0 0 0 .034.696c.263.397.997.408 1.679-.225.169-.156.32-.304.473-.48.3-.344.4-.47.8-1.024.005-.006.006-.014.004-.018-.003-.007-.009-.01-.02-.01-.267.007-.5.087-.725.255-.065.048-.159.041-.2-.021-.046-.07-.013-.163.062-.215.363-.253.76-.298 1.166-.367 0 0 .028.002.051-.03.167-.213.292-.405.47-.621.178-.22.41-.42.586-.572.246-.212.404-.283.564-.37.043-.022-.005-.049-.018-.049-.896-.168-1.827-.386-2.717-.056-.616.23-.887.718-.757 1.045.093.231.397.27.683.13a1.55 1.55 0 0 0 .611-.544c.087-.134.27-.038.171.195-.26.611-.757 1.097-1.363 1.118-.516.016-.849-.363-.848-.831.002-.924 1.03-1.532 2.11-1.622 1.301-.108 2.533.239 3.825.395.989.12 1.938.123 2.932-.106.118-.025.2.05.193.168-.01.172-.143.337-.47.516-.373.204-.763.266-1.17.27-.984.008-1.901-.376-2.85-.582.002.041.012.091-.023.117-.525.388-1 .782-1.318 1.334-.011.013-.005.025.013.024.277-.015.525-.022.783-.042.045-.004.047-.015.043-.048a.64.64 0 0 1 .2-.558c.172-.153.387-.17.53-.06.16.126.147.353.058.523a.63.63 0 0 1-.382.31s-.03.006-.026.034c.006.043.2.151.217.18.017.027.008.07-.021.102a.123.123 0 0 1-.095.045c-.033 0-.053-.012-.096-.035a.92.92 0 0 1-.27-.217c-.024-.031-.037-.032-.099-.029-.279.017-.714.059-1.009.096-.071.008-.082.022-.096.047-.47.775-.972 1.61-1.523 2.17-.592.6-1.083.758-1.604.762zM19.05 10.71c-.091.158-1.849 2.834-1.96 3.11-.035.088-.04.155-.004.204.092.124.297.051.425-.038.381-.262.645-.58.937-.858.017-.013.046-.018.065 0 .043.04.106.091.15.137a.04.04 0 0 1 .002.057 5.873 5.873 0 0 1-.904.911c-.47.364-.939.457-1.172.224a.508.508 0 0 1-.14-.316c-.002-.057-.031-.06-.058-.034-.278.275-.76.579-1.198.362-.366-.18-.451-.618-.383-.986.001-.008-.006-.06-.051-.03a1.28 1.28 0 0 1-.3.162.853.853 0 0 1-.366.077.518.518 0 0 1-.451-.253.759.759 0 0 1-.095-.347c-.001-.011-.017-.032-.033-.005-.3.457-.579.899-.875 1.363-.016.022-.03.036-.06.037l-.587.001c-.036 0-.053-.028-.034-.063.104-.2.674-1.03 1.06-1.736.107-.194.085-.294.019-.337-.083-.054-.248.027-.387.133-.379.287-.697.735-.859.935-.095.117-.185.291-.433.56-.391.425-.91.669-1.408.5a.848.848 0 0 1-.546-.58c-.015-.052-.044-.066-.073-.032-.08.1-.245.249-.383.342-.015.011-.052.033-.084.017a.851.851 0 0 1-.152-.199.07.07 0 0 1 .016-.08c.197-.173.305-.271.391-.38.064-.08.113-.17.17-.315.12-.302.393-.866.938-1.158a1.81 1.81 0 0 1 .652-.219c.1-.01.183.002.213.08.011.033.039.105.056.158.011.032.003.057-.035.071-.32.122-.643.311-.865.61-.253.338-.321.746-.152.98.123.17.322.2.514.139.29-.092.538-.363.666-.663.138-.329.16-.717.058-1.059-.016-.059-.001-.104.037-.136.077-.063.184-.112.215-.128a.14.14 0 0 1 .182.045c.106.157.163.378.17.607.006.049.026.05.05.025.19-.202.366-.418.568-.58.185-.147.422-.267.643-.262.286.006.428.2.419.546-.001.044.03.04.051.011a1.19 1.19 0 0 1 .24-.264c.198-.163.4-.236.611-.222.26.02.468.257.425.527a.53.53 0 0 1-.281.406.362.362 0 0 1-.405-.044.336.336 0 0 1-.096-.322c.005-.025-.027-.048-.054-.02-.254.264-.273.606-.107.76.183.17.458.056.658-.075.366-.239.65-.563.979-.813.218-.166.467-.314.746-.351a.87.87 0 0 1 .454.052c.2.081.326.25.342.396.004.043.036.048.063.01.158-.246 1.005-1.517 1.075-1.65.02-.041.044-.047.089-.047h.606c.035 0 .051.02.036.047zm-2.32 2.204a.053.053 0 0 0-.003.04c.003.02.03.04.056.05.01.003.015.01.004.032-.075.16-.143.252-.237.391a1.472 1.472 0 0 1-.3.325c-.178.147-.424.307-.628.2-.09-.047-.13-.174-.127-.276.004-.288.132-.584.369-.875.288-.355.607-.539.816-.438.216.103.148.354.05.55zm-5.949-1.881a.398.398 0 0 1 .132-.345c.057-.05.133-.062.18-.022.052.045.027.157-.026.234a.43.43 0 0 1-.245.177c-.018.004-.034-.004-.041-.044z';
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
    glossblack: phy({side: DS, color: 0x050506, roughness: .3, clearcoat: 1, clearcoatRoughness: .04}),
    ledge: phy({color: paint, roughness: .4, specularIntensity: .3, clearcoat: .12, clearcoatRoughness: .1, envMapIntensity: .15}),
    gap: std({color: 0x010101, roughness: 1, envMapIntensity: 0}),
    under: std({color: 0x060606, roughness: 1, envMapIntensity: .15, side: DS}),
    trim: std({color: 0x050506, roughness: .5, envMapIntensity: .28, side: DS}),
    matte: std({color: 0x101113, roughness: .78, envMapIntensity: .55, side: DS}),
    mirror: std({color: 0x9aa6b2, metalness: 1, roughness: .06, emissive: 0x46525e, emissiveIntensity: .55, side: DS}),
    satin: phy({color: 0x030304, roughness: .5, specularIntensity: .3, envMapIntensity: .3, side: DS}),
    dark: std({color: 0x040405, roughness: .8, envMapIntensity: .15, side: DS}),
    mesh: std({color: 0x16181b, roughness: .7, metalness: .3, side: DS}),
    chrome: std({color: 0xf2f4f6, metalness: 1, roughness: .12, side: DS}),
    chromeD: std({color: 0xb9c0c6, metalness: .9, roughness: .3, side: DS}),
    reflector: std({color: 0xffffff, metalness: .55, roughness: .25, side: DS, emissive: 0xfff1d6, emissiveIntensity: 0, envMapIntensity: 1.5}),
    reflC: std({color: 0xffffff, metalness: .35, roughness: .3, side: DS}), bezel: phy({color: 0xc3ccd3, roughness: .22, metalness: .15, clearcoat: 1}),
    lens: phy({color: 0xffffff, transparent: true, opacity: .10, roughness: .03, clearcoat: 1, depthWrite: false}),
    lensC: phy({color: 0xf4ead8, transparent: true, opacity: .12, roughness: .12, clearcoat: 1, depthWrite: false}),
    amber: phy({color: 0xff9412, transparent: true, opacity: .8, roughness: .1, clearcoat: 1, emissive: 0xff8a10, emissiveIntensity: .12}),
    tail: phy({color: 0xb00a10, roughness: .18, clearcoat: 1, clearcoatRoughness: .03, emissive: 0xff1208, emissiveIntensity: .1}),
    backup: phy({color: 0xd9d4d2, roughness: .15, clearcoat: 1}),
    fog: phy({side: DS, color: 0xdfe4e8, metalness: .25, roughness: .2, clearcoat: 1, emissive: 0xfff4d8, emissiveIntensity: 0}),
    glass: phy({color: 0x0a0d10, transparent: true, opacity: .46, roughness: .02, metalness: 0, clearcoat: 1, clearcoatRoughness: 0, envMapIntensity: 1.2, side: DS, depthWrite: false}),
    glassW: phy({color: 0x0b0f11, transparent: true, opacity: .26, roughness: .02, clearcoat: 1, clearcoatRoughness: 0, envMapIntensity: .4, side: DS, depthWrite: false}),
    plate: std({color: 0x17191d, roughness: .4}),
    seat: std({color: 0x0b0b0d, roughness: .55, envMapIntensity: .7}), seatin: std({color: 0x9d9c99, roughness: .95, envMapIntensity: 1.1}), dash: std({color: 0x050506, roughness: .9, envMapIntensity: .3, side: DS}), cabin: std({color: 0x030304, roughness: 1, envMapIntensity: .15, side: DS}),
    tire: std({color: 0x0c0c0d, roughness: .82, envMapIntensity: .7, side: DS}),
    rim: std({color: 0xc9ccd0, metalness: .85, roughness: .26, envMapIntensity: 1.6}), rimlip: std({color: 0xe8ebee, metalness: 1, roughness: .2, envMapIntensity: 1.7, side: DS}),
    barrel: std({color: 0x85888c, metalness: .8, roughness: .4, side: DS}),
    rotor: std({color: 0x6a6d70, metalness: .8, roughness: .42, side: DS}), caliper: std({color: 0x24262a, metalness: .4, roughness: .5}),
  };
  /* the inside of every body panel is plain black, so you never see through the car */
  ['paint', 'ledge', 'gap', 'amber', 'tail', 'backup', 'bezel', 'plate'].forEach(k => { M[k].side = DS; if (!M[k].transparent) M[k].onBeforeCompile = s => { s.fragmentShader = s.fragmentShader.replace('#include <dithering_fragment>', '#include <dithering_fragment>\n if (!gl_FrontFacing) gl_FragColor = vec4(.004, .004, .005, 1.);'); }; });
  /* honeycomb for the grille and hood vents */
  { const c = document.createElement('canvas'); c.width = 56; c.height = 97; const x = c.getContext('2d'); x.fillStyle = '#000'; x.fillRect(0, 0, 56, 97); x.strokeStyle = '#fff'; x.lineWidth = 9;
    const hex = (cx, cy) => { x.beginPath(); for (let i = 0; i < 7; i++) { const a = Math.PI / 6 + i * Math.PI / 3; x[i ? 'lineTo' : 'moveTo'](cx + 32.3 * Math.cos(a), cy + 32.3 * Math.sin(a)); } x.stroke(); };
    [[28, 0], [28, 97], [0, 48.5], [56, 48.5]].forEach(p => hex(...p));
    const t = new THREE.CanvasTexture(c); t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 4; M.mesh.map = t; M.mesh.color.set(0x1d1f22); M.mesh.envMapIntensity = .5; }
  /* tail lamp lenses: ribbed, brighter lower band, dark at the edges */
  { const c = document.createElement('canvas'); c.width = 64; c.height = 256; const x = c.getContext('2d'); const g = x.createLinearGradient(0, 0, 0, 256);
    [[0, '#5a0508'], [.12, '#a80a10'], [.5, '#8c070c'], [.62, '#74060a'], [.66, '#e01a1e'], [.9, '#c20f14'], [1, '#6a0508']].forEach(s => g.addColorStop(...s)); x.fillStyle = g; x.fillRect(0, 0, 64, 256);
    x.fillStyle = 'rgba(0,0,0,.28)'; for (let i = 0; i < 256; i += 8) x.fillRect(0, i, 64, 3); x.fillStyle = 'rgba(255,120,110,.16)'; for (let i = 0; i < 64; i += 16) x.fillRect(i, 0, 6, 256);
    const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.wrapS = THREE.RepeatWrapping; t.anisotropy = 4; M.tail.map = t; M.tail.emissiveMap = t; M.tail.color.set(0xffffff); M.tail.emissive.set(0xff8070); }
  /* headlamp: faceted reflector around a shielded bulb, seen through the clear lens; corner lamp: fine ribs */
  { const tex = (w, h, f) => { const c = document.createElement('canvas'); c.width = w; c.height = h; f(c.getContext('2d')); const t = new THREE.CanvasTexture(c); t.colorSpace = THREE.SRGBColorSpace; t.anisotropy = 8; return t; };
    let seed = 7; const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
    M.reflector.map = tex(768, 320, x => { x.fillStyle = '#aab4bc'; x.fillRect(0, 0, 768, 320);
      for (let i = 0; i < 12; i++) for (let j = 0; j < 5; j++) { const g = x.createLinearGradient(i * 64, j * 64, i * 64 + 64 * rnd(), j * 64 + 64), a = 170 + 85 * rnd(), b = 175 + 80 * rnd(), k = v => `rgb(${v * .95 | 0},${v * .99 | 0},${v | 0})`; g.addColorStop(0, k(a)); g.addColorStop(1, k(b)); x.fillStyle = g; x.fillRect(i * 64, j * 64, 64, 64); }
      x.strokeStyle = 'rgba(255,255,255,.55)'; x.lineWidth = 3; for (let i = 0; i < 13; i++) { x.beginPath(); x.moveTo(i * 64, 0); x.lineTo(i * 64, 320); x.stroke(); } for (let j = 0; j < 6; j++) { x.beginPath(); x.moveTo(0, j * 64); x.lineTo(768, j * 64); x.stroke(); }
      const e = (cx, cy, rx, ry, f, a = 0) => { x.beginPath(); x.ellipse(cx, cy, rx, ry, a, 0, 7); x.fillStyle = f; x.fill(); };
      x.filter = 'blur(5px)';
      e(480, 150, 120, 46, 'rgba(96,106,114,.45)', -.1); e(470, 140, 60, 16, '#ffffff', -.1); e(300, 236, 90, 20, 'rgba(255,255,255,.85)', .1); x.filter = 'none'; });
    M.reflC.map = tex(256, 256, x => { x.fillStyle = '#d9d6cf'; x.fillRect(0, 0, 256, 256); for (let i = 0; i < 256; i += 6) { x.fillStyle = 'rgba(60,55,48,.28)'; x.fillRect(i, 0, 2, 256); } [40, 100, 160, 220].forEach(y => { x.fillStyle = 'rgba(80,70,58,.35)'; x.fillRect(0, y, 256, 9); x.fillStyle = 'rgba(255,255,255,.6)'; x.fillRect(0, y + 9, 256, 10); }); }); }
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
      if (n === 'reflector' || n === 'reflC') { const p = o.geometry.attributes.position, uv = new Float32Array(p.count * 2), v = new THREE.Vector3(), hd = n === 'reflector';
        for (let i = 0; i < p.count; i++) { v.fromBufferAttribute(p, i).applyMatrix4(o.matrixWorld); const z = Math.abs(v.z); uv[2 * i] = hd ? (z - 12) / 11.8 : (z - v.x + 53) / 12; uv[2 * i + 1] = (v.y - 21.2) / 4.8; }
        o.geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2)); }
      if (n === 'mesh') { const p = o.geometry.attributes.position, uv = new Float32Array(p.count * 2), v = new THREE.Vector3();   // flat projection: from the front for the grille, from above for the vents
        for (let i = 0; i < p.count; i++) { v.fromBufferAttribute(p, i).applyMatrix4(o.matrixWorld); const top = v.x < 62; uv[2 * i] = v.z / .62; uv[2 * i + 1] = (top ? v.x : v.y) / 1.07; }
        o.geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2)); }
      if (n.startsWith('glass') || n.startsWith('lens')) o.renderOrder = 2; });
    [...g.scene.children].forEach(o => { const n = o.name;
      if (/^(wheel|brake)/.test(n)) { car.add(o); if (n.startsWith('wheel')) wheels.push(o); }
      else { body.add(o); if (/^glass[LR]$/.test(n)) { panes[n.slice(-1)] = o; o.userData.y = o.position.y; o.traverse(q => { if (q.isMesh) q.material = paneM; }); } } });
    wheels.forEach(w => { w.userData.q = w.quaternion.clone(); w.userData.s = w.position.z > 0 ? 1 : -1; });
    label((x, w, h) => { x.fillStyle = '#15171b'; x.fillRect(0, 0, w, h); x.strokeStyle = '#8b9097'; x.lineWidth = 6; x.strokeRect(6, 6, w - 12, h - 12);
      x.fillStyle = '#e9ecef'; x.font = 'italic 900 ' + h * .52 + 'px system-ui,Arial'; x.textAlign = 'center'; x.textBaseline = 'middle'; x.fillText('COBRA', w / 2, h * .54, w * .8); }, 11.6, 5.6, [-86.14, 29.2, 0], [0, -Math.PI / 2, 0]);
    label((x, w, h) => { x.fillStyle = '#eef1f4'; x.font = 'italic 900 ' + h * .95 + 'px system-ui,Arial'; x.textAlign = 'center'; x.textBaseline = 'middle'; x.fillText('SVT', w / 2, h * .55); }, 3.6, 1.35, [-86.12, 33.0, -11.6], [0, -Math.PI / 2 - .03, 0], 80);
    /* cobra badges, traced from the real emblem (badge.png: light = silver, dark = black enamel, alpha = outline): a few stacked layers give it thickness */
    new THREE.TextureLoader().load(new URL('badge.png?v=43', import.meta.url).href, t => { t.anisotropy = 8; t.colorSpace = THREE.SRGBColorSpace;
      const top = std({map: t, emissive: 0xffffff, emissiveMap: t, emissiveIntensity: .32, metalness: .4, roughness: .22, envMapIntensity: 1.6, alphaTest: .5, side: DS}), base = std({map: t, color: 0x000000, roughness: .5, alphaTest: .5, side: DS}), ar = t.image.width / t.image.height;
      const badge = (parent, h, pos, ry, flip) => { const g = new THREE.Group(), geo = new THREE.PlaneGeometry(h * ar, h); for (let i = 0; i < 5; i++) { const m = new THREE.Mesh(geo, i === 4 ? top : base); m.position.z = i * h * .012; g.add(m); }
        g.scale.x = flip ? -1 : 1; g.position.set(...pos); g.rotation.y = ry; parent.add(g); };
      badge(body, 3.3, [83.0, 23.5, 0], Math.PI / 2, false);
      badge(body, 3.0, [31.9, 22.9, 35.01], 0, false); badge(body, 3.0, [31.9, 22.9, -35.01], Math.PI, true);   // heads toward the front on both fenders
      wheels.forEach(w => badge(w, 1.7, [0, 0, /F/.test(w.name) ? -2.0 : -4.0], 0, false)); if (paused) draw(performance.now()); });
    /* Ford oval on the trunk, right of the plate: black field, chrome rim and script like the real one (shape from Simple Icons, CC0) */
    { const c = document.createElement('canvas'), x = c.getContext('2d'), k = 32; c.width = 24 * k; c.height = 9 * k; x.scale(k, k); x.translate(0, -7.5);
      const gr = x.createLinearGradient(0, 7.5, 0, 16.5); gr.addColorStop(0, '#ffffff'); gr.addColorStop(.55, '#c3c9d0'); gr.addColorStop(1, '#eef1f4');
      x.fillStyle = gr; x.beginPath(); x.ellipse(12, 12, 12, 4.5, 0, 0, 7); x.fill(); x.fillStyle = '#0c0d10'; x.fill(new Path2D(FORD));
      const t = new THREE.CanvasTexture(c); t.anisotropy = 8; t.colorSpace = THREE.SRGBColorSpace;
      const geo = new THREE.PlaneGeometry(3.5, 3.5 * 9 / 24), g = new THREE.Group(), top = std({map: t, emissive: 0xffffff, emissiveMap: t, emissiveIntensity: .32, metalness: .4, roughness: .22, envMapIntensity: 1.6, alphaTest: .5}), rim = std({map: t, color: 0x8f959c, metalness: .6, roughness: .35, alphaTest: .5});
      for (let i = 0; i < 5; i++) { const m = new THREE.Mesh(geo, i === 4 ? top : rim); m.position.z = i * .035; g.add(m); }
      g.position.set(-85.93, 32.9, 13); g.rotation.y = -Math.PI / 2 + .033; body.add(g); }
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
  const HOME = ctl.target.clone(), SEATS = {at: new THREE.Vector3(-6, 30, 0), from: new THREE.Vector3(92, 47, -30)};   // through the windshield, from above the hood
  let dist = 330, dist0 = 330;
  const seatDist = () => 116 / Math.min(1.5, cam.aspect) * 1.4;
  function size() { const w = wrap.clientWidth, h = wrap.clientHeight; if (!w || !h) return; renderer.setSize(w, h, false); cam.aspect = w / h;
    dist = Math.max(215, 418 / Math.min(2.2, cam.aspect)); dist0 = dist; if (cam.userData.seats) dist = seatDist(); if (!cam.userData.set) { cam.userData.set = 1; cam.position.set(...VIEWS.front34); } cam.position.sub(ctl.target).setLength(dist).add(ctl.target); cam.updateProjectionMatrix(); }
  let fly = null;
  function view(n) { const seats = n === 'seats', to = seats ? SEATS.at : HOME, d0 = cam.position.distanceTo(ctl.target), d1 = seats ? seatDist() : n === 'side' ? dist0 * 1.09 : dist0;
    const dirA = cam.position.clone().sub(ctl.target).normalize(), dirB = (seats ? SEATS.from.clone() : new THREE.Vector3(...VIEWS[n])).normalize(), tA = ctl.target.clone(), t0 = performance.now();
    cam.userData.seats = seats; dist = d1; ctl.enableRotate = !seats; ctl.autoRotate = false; idleAt = seats ? 0 : t0 + 12000;   // up close the car stays put: turning would take the camera through the roof
    fly = now => { const u = Math.min(1, (now - t0) / 600), k = u * u * (3 - 2 * u); ctl.target.lerpVectors(tA, to, k); cam.position.lerpVectors(dirA, dirB, k).setLength(d0 + (d1 - d0) * k).add(ctl.target); if (u >= 1) fly = null; }; }
  new ResizeObserver(size).observe(wrap); size();
  renderer.setAnimationLoop(now => { if (paused) return; if (wrap.offsetParent && !document.hidden) { if (fly) fly(now); draw(now); } else last = now; });
  const setPaint = c => { const my = c === 'mystic';   // Mystic: the '96-only colour-shift paint
    paintM.color.set(my ? '#2a1838' : c); paintM.metalness = my ? .75 : 0; paintM.iridescence = my ? 1 : 0; paintM.iridescenceIOR = 2.1; paintM.iridescenceThicknessRange = [380, 420]; paintM.needsUpdate = true; M.ledge.color.copy(paintM.color); };
  return {setPaint, view, draw, size, cam, ctl, renderer, scene, M, st, pause: v => { paused = v; }};
}
