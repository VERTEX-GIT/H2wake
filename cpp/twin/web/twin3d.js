// H2WAKE digital twin, 3D viewer.  Replays the twin's per-frame record
// (run_*.json, from h2wake_twin --csv) on the CAD meshes (meshes.json, from
// cpp/twin/assets/*.obj) with the same kinematics as cpp/twin/twin.cpp.
// World units: mm, table z = 0, +y towards the user, z up.
{
const $ = id => document.getElementById(id);
const msg = $('v3msg');
const segs = [[0,'부팅'],[3,'착석'],[6,'좌우 흔들기'],[18,'다가오기'],[22,'깨어 있음'],[24,'눈 감기 3 s'],[27,'깨어 있음'],[29,'눈 감기 4 s'],[33,'약한 찡그림'],[37,'눈 감기 4 s'],[41,'강한 찡그림'],[45,'깨어 있음'],[48,'자리 이탈'],[50,'자리 비움'],[58,'복귀']];
const statusKo = {'NO FACE':'얼굴 없음','AWAKE':'깨어 있음','EYES CLOSED':'눈 감음','ONE EYE CLOSED':'한쪽 눈 감음','DROWSY':'졸음','INVALID EAR':'EAR 오류'};
const files = ['scene.json','meshes.json','run_base.json','run_aim.json'];
let got = 0;
const load = u => fetch(u).then(r => {
  if (!r.ok) throw new Error(u + ' ' + r.status);
  return r.json();
}).then(j => { got++; msg.textContent = `3D 데이터 불러오는 중… ${got}/${files.length}`; return j; });

Promise.all(files.map(load)).then(([cfg, meshes, base, aim]) => start(cfg, meshes, {base, aim}))
  .catch(e => { msg.textContent = '3D 데이터를 불러오지 못했습니다: ' + e.message; });

function start(cfg, meshes, runs) {
  if (!window.THREE) { msg.textContent = '3D 라이브러리를 불러오지 못했습니다.'; return; }
  const T = THREE, rad = d => d * Math.PI / 180;
  const wrap = $('v3'), canvas = $('v3c');
  const renderer = new T.WebGLRenderer({canvas, antialias: true});
  renderer.setPixelRatio(Math.min(devicePixelRatio || 1, 2));
  const scene = new T.Scene();
  const world = new T.Group();           // z-up world inside three's y-up scene
  world.rotation.x = -Math.PI / 2;
  scene.add(world);
  scene.add(new T.HemisphereLight(0xffffff, 0x8a8a99, 0.75));
  const sun = new T.DirectionalLight(0xffffff, 0.75);
  sun.position.set(900, 1500, 1200);
  scene.add(sun);
  const grid = new T.GridHelper(3000, 30, 0x9aa3bd, 0xc9cfe0);
  grid.position.set(0, 0, -400);
  scene.add(grid);

  // Wall behind the user, drawn like the C++ twin's wall.
  const wc = document.createElement('canvas');
  wc.width = 1500; wc.height = 750;
  const g = wc.getContext('2d');
  g.fillStyle = 'rgb(215,200,70)'; g.fillRect(0, 0, 1500, 750);
  g.strokeStyle = '#5a5a5a'; g.lineWidth = 18; g.strokeRect(1050, 60, 400, 500);
  g.fillStyle = 'rgb(205,215,205)'; g.fillRect(1068, 78, 364, 464);
  g.fillStyle = '#5a5a5a'; g.fillRect(1245, 78, 10, 464);
  g.fillStyle = 'rgb(170,110,40)'; g.fillRect(120, 180, 210, 570);
  g.fillStyle = '#3c3c3c'; g.fillRect(0, 700, 1500, 50);
  world.add(quad(new T.CanvasTexture(wc), [[-3000,2200,2250],[3000,2200,2250],[3000,2200,-750],[-3000,2200,-750]]));

  // Base box (not in the 3MF: size from the photo).
  const [bw, bd, bh] = cfg.box;
  const pink = new T.MeshStandardMaterial({color: 0xf2a7d8, roughness: .7});
  const magenta = new T.MeshStandardMaterial({color: 0xe36fc0, roughness: .6});
  const box = new T.Mesh(new T.BoxGeometry(bw, bd, bh), pink);
  box.position.set(0, 0, bh / 2);
  world.add(box);
  const oled = new T.Mesh(new T.PlaneGeometry(60, 30), new T.MeshBasicMaterial({color: 0x111111}));
  oled.position.set(-55, 30, bh + .5);
  world.add(oled);

  const meshOf = (m, mat) => {
    const geo = new T.BufferGeometry();
    geo.setAttribute('position', new T.Float32BufferAttribute(m.v, 3));
    geo.setIndex(m.f);
    geo.computeVertexNormals();
    return new T.Mesh(geo, mat);
  };
  const posed = () => { const o = new T.Group(); o.matrixAutoUpdate = false; world.add(o); return o; };
  const yokeG = posed(), headG = posed();
  yokeG.add(meshOf(meshes.yoke, pink));
  headG.add(meshOf(meshes.frame, magenta));

  // Fan: dark disc + rotor in the frame's x-z plane, airflow along +y.
  const fanR = 66;
  const disc = new T.Mesh(new T.CircleGeometry(fanR, 48), new T.MeshStandardMaterial({color: 0x26262b, side: T.DoubleSide}));
  disc.rotation.x = Math.PI / 2;
  headG.add(disc);
  const rotor = new T.Group();
  rotor.position.y = 4;
  const bladeMat = new T.MeshStandardMaterial({color: 0x44444c, side: T.DoubleSide});
  for (let i = 0; i < 7; i++) {
    const b = new T.Mesh(new T.BoxGeometry(fanR - 12, 2, 20), bladeMat);
    b.position.x = (fanR - 12) / 2 + 8;
    const arm = new T.Group();
    arm.rotation.y = i * 2 * Math.PI / 7;
    b.rotation.x = .35;
    arm.add(b);
    rotor.add(arm);
  }
  rotor.add(new T.Mesh(new T.CylinderGeometry(16, 16, 8, 24), bladeMat));
  headG.add(rotor);
  const coneGeo = new T.ConeGeometry(150, 800, 40, 1, true);
  coneGeo.rotateX(Math.PI);
  coneGeo.translate(0, 400, 0);
  const cone = new T.Mesh(coneGeo, new T.MeshBasicMaterial({color: 0xff7a2f, transparent: true, opacity: .16, side: T.DoubleSide, depthWrite: false}));
  cone.layers.set(1);
  headG.add(cone);

  // Webcam on top of the frame.
  const camUp = cfg.camera_up, camFwd = cfg.camera_forward;
  const webcam = new T.Mesh(new T.BoxGeometry(56, 30, 44), new T.MeshStandardMaterial({color: 0x1d1d20}));
  webcam.position.set(0, camFwd - 15, camUp);
  headG.add(webcam);
  const lens = new T.Mesh(new T.CylinderGeometry(9, 9, 4, 20), new T.MeshStandardMaterial({color: 0x3355aa}));
  lens.position.set(0, camFwd, camUp);
  headG.add(lens);
  const line = (a, b, color) => {
    const l = new T.Line(new T.BufferGeometry().setFromPoints([new T.Vector3(...a), new T.Vector3(...b)]), new T.LineBasicMaterial({color}));
    l.layers.set(1);
    headG.add(l);
    return l;
  };
  const fanAxis = line([0, 0, 0], [0, 1100, 0], 0x9aa3bd);
  line([0, camFwd, camUp], [0, 1100, camUp], 0x18a058);

  // Person billboard and face marker.
  const tl = new T.TextureLoader();
  const tex = ['open','closed','squint_light','squint_strong'].map(n => tl.load('person_' + n + '.jpg'));
  const personGeo = new T.BufferGeometry();
  personGeo.setAttribute('position', new T.Float32BufferAttribute(new Array(12).fill(0), 3));
  personGeo.setAttribute('uv', new T.Float32BufferAttribute([0,1, 1,1, 1,0, 0,0], 2));
  personGeo.setIndex([0, 2, 1, 0, 3, 2]);
  const personMat = new T.MeshBasicMaterial({map: tex[0], side: T.DoubleSide});
  const person = new T.Mesh(personGeo, personMat);
  person.frustumCulled = false;
  world.add(person);
  const faceDot = new T.Mesh(new T.SphereGeometry(9, 16, 12), new T.MeshBasicMaterial({color: 0xe02020}));
  faceDot.layers.set(1);
  world.add(faceDot);
  const hit = new T.Mesh(new T.RingGeometry(14, 22, 32), new T.MeshBasicMaterial({color: 0xff7a2f, side: T.DoubleSide}));
  hit.layers.set(1);
  world.add(hit);

  function quad(map, c) {
    const geo = new T.BufferGeometry();
    geo.setAttribute('position', new T.Float32BufferAttribute(c.flat(), 3));
    geo.setAttribute('uv', new T.Float32BufferAttribute([0,1, 1,1, 1,0, 0,0], 2));
    geo.setIndex([0, 2, 1, 0, 3, 2]);
    return new T.Mesh(geo, new T.MeshBasicMaterial({map, side: T.DoubleSide}));
  }

  // Cameras: the orbit view and the webcam (rendered as an inset).
  const view = new T.PerspectiveCamera(42, 1, 10, 30000);
  view.layers.enable(1);
  const presets = {
    side: [[1250, 700, 350], [0, 230, -330]],
    top: [[0, 2100, -360], [0, 0, -360]],
    user: [[260, 480, -430], [0, 260, 0]],
    back: [[-500, 650, 700], [0, 330, -500]],
  };
  const controls = new T.OrbitControls(view, canvas);
  controls.enableDamping = true;
  controls.maxDistance = 6000;
  const setView = k => { view.position.set(...presets[k][0]); controls.target.set(...presets[k][1]); controls.update(); };
  setView('side');
  const vfov = 2 * Math.atan(Math.tan(rad(cfg.hfov) / 2) * 0.75) * 180 / Math.PI;
  const devcam = new T.PerspectiveCamera(vfov, 4 / 3, 10, 12000);
  devcam.matrixAutoUpdate = false;
  world.add(devcam);

  // Same kinematics as Kinematics::head in twin.cpp.
  const V = (x, y, z) => new T.Vector3(x, y, z);
  function orient(yaw, pitch) {
    const cp = Math.cos(pitch), sp = Math.sin(pitch), c = Math.cos(yaw), s = Math.sin(yaw);
    const Y = v => V(v.x * c + v.y * s, -v.x * s + v.y * c, v.z);
    return {r: Y(V(1, 0, 0)), f: Y(V(0, cp, -sp)), u: Y(V(0, sp, cp)), p: V(0, 0, cfg.pivot_height)};
  }
  const setPose = (obj, o) => { obj.matrix.makeBasis(o.r, o.f, o.u).setPosition(o.p); obj.matrixWorldNeedsUpdate = true; };

  // State and controls.
  let mode = 'base', t = runs.base.t[0], playing = !matchMedia('(prefers-reduced-motion: reduce)').matches, speed = 1, last = 0;
  const t0 = runs.base.t[0], t1 = runs.base.t[runs.base.t.length - 1];
  const scrub = $('v3t');
  scrub.min = t0; scrub.max = t1; scrub.step = 0.033;
  const playBtn = $('v3play');
  const setPlay = p => { playing = p; playBtn.textContent = p ? '일시정지' : '재생'; playBtn.setAttribute('aria-pressed', p); };
  setPlay(playing);
  playBtn.addEventListener('click', () => setPlay(!playing));
  scrub.addEventListener('input', () => { t = +scrub.value; });
  $('v3speed').addEventListener('change', e => { speed = +e.target.value; });
  document.querySelectorAll('[data-run]').forEach(b => b.addEventListener('click', () => {
    mode = b.dataset.run;
    document.querySelectorAll('[data-run]').forEach(x => x.setAttribute('aria-pressed', x === b));
  }));
  document.querySelectorAll('[data-view]').forEach(b => b.addEventListener('click', () => setView(b.dataset.view)));
  const segEl = $('v3seg');
  segEl.innerHTML = segs.map((s, i) => `<button data-i="${i}">${s[1]}</button>`).join('');
  segEl.addEventListener('click', e => { const b = e.target.closest('button'); if (b) t = Math.max(t0, segs[+b.dataset.i][0] + .05); });
  wrap.addEventListener('keydown', e => { if (e.code === 'Space' && e.target === canvas) { e.preventDefault(); setPlay(!playing); } });

  const idxAt = (q, tt) => {
    let lo = 0, hi = q.t.length - 1;
    while (lo < hi) { const m = (lo + hi) >> 1; if (q.t[m] < tt) lo = m + 1; else hi = m; }
    return lo;
  };
  const hud = $('v3hud');
  const fmt = v => v === null ? '–' : v;
  let lastHud = '';

  function frame(now) {
    const dt = last ? Math.min(.1, (now - last) / 1000) : 0;
    last = now;
    if (playing) { t += dt * speed; if (t > t1) t = t0; }
    const q = runs[mode], i = idxAt(q, t);
    const pan = q.pan[i], tilt = q.tilt[i], fan = !!q.fan[i];
    const yaw = rad(pan - 90), pitch = rad(tilt - 90);
    setPose(yokeG, orient(yaw, 0));
    const h = orient(yaw, pitch);
    setPose(headG, h);
    const cam = h.p.clone().addScaledVector(h.f, camFwd).addScaledVector(h.u, camUp);
    devcam.matrix.makeBasis(h.r, h.u, h.f.clone().negate()).setPosition(cam);
    devcam.matrixWorldNeedsUpdate = true;
    if (fan) rotor.rotation.y += dt * 40;
    cone.visible = fan;
    fanAxis.material.color.set(fan ? 0xff7a2f : 0x9aa3bd);

    person.visible = faceDot.visible = !!q.p[i];
    if (q.p[i]) {
      const F = V(q.fx[i], q.fy[i], q.fz[i]);
      const n = V(cam.x - F.x, cam.y - F.y, 0).normalize();
      const ez = V(0, 0, 1), ex = V().crossVectors(ez, n).normalize();
      const P = cfg.person, s = P.mm_per_px;
      const at = (u, v) => F.clone().addScaledVector(ex, (u - P.face_px[0]) * s).addScaledVector(ez, -(v - P.face_px[1]) * s);
      const c = [at(0, 0), at(P.w, 0), at(P.w, P.h), at(0, P.h)];
      const pos = personGeo.attributes.position;
      c.forEach((p, k) => pos.setXYZ(k, p.x, p.y, p.z));
      pos.needsUpdate = true;
      personMat.map = tex[q.e[i]];
      faceDot.position.copy(F);
      // Where the fan axis crosses the person's plane.
      const d = F.clone().sub(h.p), along = d.dot(h.f);
      hit.visible = true;
      hit.position.copy(h.p).addScaledVector(h.f, along);
      hit.lookAt(hit.position.clone().add(h.f));
      hit.material.color.set(fan ? 0xff7a2f : 0x9aa3bd);
    } else hit.visible = false;

    controls.update();
    const w = canvas.clientWidth, H = canvas.clientHeight;
    renderer.setScissorTest(false);
    renderer.setViewport(0, 0, w, H);
    scene.background = bg;
    renderer.render(scene, view);
    const pw = Math.round(Math.min(w * .34, 360)), ph = Math.round(pw * .75), m = 10;
    renderer.setScissorTest(true);
    renderer.setScissor(w - pw - m, H - ph - m, pw, ph);
    renderer.setViewport(w - pw - m, H - ph - m, pw, ph);
    renderer.render(scene, devcam);
    const inset = $('v3inset');
    inset.style.width = pw + 'px'; inset.style.height = ph + 'px';

    if (document.activeElement !== scrub) scrub.value = t;
    let seg = segs[0][1];
    segs.forEach(s => { if (t >= s[0]) seg = s[1]; });
    const st = q.st[i];
    const html = `<b>t ${t.toFixed(1)} s · ${seg}</b><span class="st s-${st.replace(/ /g, '')}">${statusKo[st] || st}</span>` +
      `<span>EAR ${fmt(q.el[i])} / ${fmt(q.er[i])}</span><span>팬 ${fan ? 'ON' : '꺼짐'} · 졸음 ${q.n[i]}회</span>` +
      `<span>pan ${pan.toFixed(1)}° · tilt ${tilt.toFixed(1)}°</span><span>팬 축↔얼굴 ${q.miss[i] === null ? '–' : q.miss[i] + ' mm'}</span>`;
    if (html !== lastHud) { hud.innerHTML = html; lastHud = html; }
    segEl.querySelectorAll('button').forEach(b => b.classList.toggle('on', segs[+b.dataset.i][1] === seg && t >= segs[+b.dataset.i][0] && (segs[+b.dataset.i + 1]?.[0] ?? 99) > t));
    requestAnimationFrame(frame);
  }

  let bg = new T.Color();
  const theme = () => { bg = new T.Color(getComputedStyle(wrap).backgroundColor || '#e9edf7'); };
  theme();
  new MutationObserver(theme).observe(document.documentElement, {attributes: true, attributeFilter: ['data-theme']});
  matchMedia('(prefers-color-scheme: dark)').addEventListener?.('change', theme);
  const resize = () => {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    renderer.setSize(w, h, false);
    view.aspect = w / h;
    view.updateProjectionMatrix();
  };
  const ro = new ResizeObserver(resize);
  ro.observe(canvas);
  resize();
  msg.textContent = '';
  requestAnimationFrame(frame);
}
}
