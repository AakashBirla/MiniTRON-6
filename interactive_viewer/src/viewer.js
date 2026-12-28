/* MiniTRON-6 interactive viewer. Scene units are mm; X forward, Y left, Z up. */
(async function () {
  'use strict';
  const T = THREE, $ = id => document.getElementById(id);
  const D = JSON.parse($('data').textContent), K = MiniKin.create(D.cfg);
  const GEO = D.cfg.geometry, LIM = D.cfg.limits, POSES = D.cfg.poses;
  const GROUPS = { shell: 'Shell', chassis: 'Chassis', electronics: 'Electronics', motor: 'Motors', gear: 'Gears', linkage: 'Linkage', thigh: 'Thigh', shin: 'Shin', wheel: 'Wheel', fastener: 'Fasteners' };
  const JOIN = { actuator: 'motor', sensor: 'electronics' };          // CAD groups folded into the ten switches
  const groupOf = p => JOIN[p.group] || p.group;
  const still = matchMedia('(prefers-reduced-motion: reduce)').matches;
  const deg = r => (r * 180 / Math.PI).toFixed(1).replace('-', '\u2212') + '\u00b0';
  const el = (tag, props, ...kids) => { const e = Object.assign(document.createElement(tag), props); e.append(...kids); return e; };
  const HOME = [38, 16];
  const start = () => ({ q: [...POSES.stand, ...POSES.stand], mirror: true, ground: true, explode: 0, opacity: 1, axis: '', cut: 0, keep: 1, flip: false,
    hidden: new Set(), axes: false, com: false, dims: false, spin: false, squat: false, sel: null });
  let S = start();

  // ---------------------------------------------------------------- renderer
  const canvas = $('view'), stage = $('stage');
  let renderer;
  try { renderer = new T.WebGLRenderer({ canvas, antialias: true, stencil: true, powerPreference: 'high-performance' }); } catch (e) {
    $('loading').textContent = 'This page needs WebGL 2, which this browser or device does not provide.'; return;
  }
  T.Object3D.DEFAULT_UP.set(0, 0, 1);
  renderer.toneMapping = T.NeutralToneMapping; renderer.toneMappingExposure = 1.0;
  renderer.shadowMap.enabled = true; renderer.shadowMap.type = T.PCFShadowMap; renderer.shadowMap.autoUpdate = false;
  renderer.localClippingEnabled = true;
  const scene = new T.Scene(), BACK = new T.Color('#e9ecee'); scene.background = BACK;
  const pm = new T.PMREMGenerator(renderer); scene.environment = pm.fromScene(new T.RoomEnvironment(), .04).texture; pm.dispose();
  scene.environmentRotation.set(Math.PI / 2, 0, 0); scene.environmentIntensity = .85;
  const camera = new T.PerspectiveCamera(28, 1, 20, 9000); camera.up.set(0, 0, 1);
  const controls = new T.OrbitControls(camera, canvas);
  controls.enableDamping = !still; controls.dampingFactor = .12; controls.minDistance = 60; controls.maxDistance = 5000; controls.autoRotateSpeed = 1.6;
  const sun = new T.DirectionalLight('#fff8ee', 1.7); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048); sun.shadow.normalBias = .6; sun.shadow.bias = -.0004; sun.shadow.radius = 3;
  const fill = new T.DirectionalLight('#eaf1ff', .9); fill.position.set(250, 900, 420);
  scene.add(sun, sun.target, fill);

  // ---------------------------------------------------------------- geometry
  async function unpack() {
    const b = atob($('geometry').textContent.trim()), a = new Uint8Array(b.length);
    for (let i = 0; i < b.length; i++) a[i] = b.charCodeAt(i);
    $('geometry').remove();
    return new Response(new Blob([a]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer();
  }
  let buf;
  try { buf = await unpack(); } catch (e) { $('loading').textContent = 'This browser is too old to unpack the model. Please use a version from 2023 or later.'; return; }
  const pad = n => n + (4 - n % 4) % 4;
  const geoms = D.geoms.map(g => {
    let at = g.at; const n = g.verts, P = new Uint16Array(buf, at, 3 * n); at = pad(at + 6 * n);
    const O = new Int16Array(buf, at, 2 * n); at += 4 * n;
    const I = new (g.wide ? Uint32Array : Uint16Array)(buf, at, 3 * g.tris), pos = new Float32Array(3 * n), nor = new Float32Array(3 * n);
    for (let i = 0; i < n; i++) {
      for (let j = 0; j < 3; j++) pos[3 * i + j] = g.lo[j] + P[3 * i + j] * g.step;
      let x = O[2 * i] / 32767, y = O[2 * i + 1] / 32767; const z = 1 - Math.abs(x) - Math.abs(y);
      if (z < 0) { const t = x; x = (1 - Math.abs(y)) * (t >= 0 ? 1 : -1); y = (1 - Math.abs(t)) * (y >= 0 ? 1 : -1); }
      const l = Math.hypot(x, y, z); nor[3 * i] = x / l; nor[3 * i + 1] = y / l; nor[3 * i + 2] = z / l;
    }
    const a = { position: new T.BufferAttribute(pos, 3), normal: new T.BufferAttribute(nor, 3), index: new T.BufferAttribute(I, 1) };
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (let i = 0; i < 3 * n; i++) { lo[i % 3] = Math.min(lo[i % 3], pos[i]); hi[i % 3] = Math.max(hi[i % 3], pos[i]); }
    return { a, lo, hi, part: g.part };
  });

  // ---------------------------------------------------------------- materials
  const U = { px: { value: 1 }, pitch: { value: 1 }, cut: { value: new T.Vector4() }, cap: { value: 0 }, sel: { value: new T.Color('#1668d8') } };
  const FINISH = { abs: [0, .74], steel: [.95, .36], alloy: [.9, .44], rubber: [0, .93], pcb: [0, .5], brass: [.95, .4], other: [.1, .52] };
  const planes = [new T.Plane()], mats = {};
  function material(p) {
    const shell = groupOf(p) === 'shell', key = p.mat + p.color + shell;
    if (mats[key]) return mats[key];
    const [metalness, roughness] = FINISH[p.mat] || FINISH.other, m = new T.MeshStandardMaterial({ color: '#' + p.color, metalness, roughness });
    m.clipShadows = true; m.forceSinglePass = true; m.userData.shell = shell;
    m.onBeforeCompile = s => {
      s.uniforms.uCut = U.cut; s.uniforms.uCap = U.cap; s.uniforms.uPitch = U.pitch; s.uniforms.uPx = U.px; s.uniforms.uSel = U.sel;
      s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nattribute vec2 aInfo; varying vec2 vInfo; varying vec3 vWorld;')
        .replace('#include <project_vertex>', '#include <project_vertex>\nvInfo = aInfo; vWorld = (modelMatrix * instanceMatrix * vec4(transformed, 1.)).xyz;');
      // Closed solids: where the cut removes the front, the first surface behind it is a back face. Drawing that face flat
      // and hatched, at the point where the view ray meets the plane, gives a true section face without extra geometry.
      s.fragmentShader = s.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec2 vInfo; varying vec3 vWorld; uniform vec4 uCut; uniform float uCap, uPitch, uPx; uniform vec3 uSel;')
        // three.js smooths cut edges in a similar way, but divides by zero on faces parallel to the cut and leaves
        // pinholes where two half-covered faces meet, so the soft edge here lies wholly on the removed side
        .replace('#include <clipping_planes_fragment>', `
          #ifdef ALPHA_TO_COVERAGE
            float cutAt = clippingPlanes[0].w - dot(vClipPosition, clippingPlanes[0].xyz), soft = clamp(.5 * fwidth(cutAt), 1e-3, .5 * uPx);
            diffuseColor.a *= smoothstep(-2. * soft, 0., cutAt); if (diffuseColor.a == 0.) discard;
          #else
            #include <clipping_planes_fragment>
          #endif`)
        .replace('#include <color_fragment>', '#include <color_fragment>\ndiffuseColor.rgb = mix(diffuseColor.rgb, uSel, .85 * vInfo.x); diffuseColor.a = mix(diffuseColor.a, 1., vInfo.x);')
        .replace('#include <metalnessmap_fragment>', '#include <metalnessmap_fragment>\nmetalnessFactor *= 1. - vInfo.x;')
        .replace('#include <emissivemap_fragment>', '#include <emissivemap_fragment>\ntotalEmissiveRadiance += uSel * .3 * vInfo.x;')
        .replace('#include <opaque_fragment>', `#include <opaque_fragment>
          vec3 ray = vWorld - cameraPosition, at = cameraPosition - ray * (dot(uCut.xyz, cameraPosition) + uCut.w) / dot(uCut.xyz, ray), an = abs(uCut.xyz);
          vec2 g = an.x > .5 ? at.yz : an.y > .5 ? at.xz : at.xy;
          int id = int(vInfo.y + .5); float c = (g.x + (id % 2 == 0 ? g.y : -g.y)) * .7071 / (uPitch * (id < 2 ? 1. : 1.5)), fw = fwidth(c);
          if (uCap > .5 && !gl_FrontFacing) {
            float line = 1. - smoothstep(.05, .05 + 1.4 * fw, abs(fract(c) - .5));
            vec3 base = mix(mix(diffuse, vec3(.8), .13), uSel, .7 * vInfo.x);
            gl_FragColor.rgb = mix(base, base * .5, line);
            #ifndef ALPHA_TO_COVERAGE
            gl_FragColor.a = 1.;
            #endif
          }`);
    };
    return mats[key] = m;
  }

  // ---------------------------------------------------------------- instances
  const robot = new T.Group(); scene.add(robot);
  const codes = Object.keys(D.parts), sets = new Map(), springs = [], M4 = new T.Matrix4();
  const inst = D.instances.map(([g, f, m, com, ex], id) => {
    const part = D.geoms[g].part, det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8]);
    const i = { id, g, part, frame: D.frames[f], m, com, ex, sign: det < 0 ? -1 : 1, w: new Float64Array(12) };
    const key = part === 'L11' ? 'spring' + id : g + '/' + i.sign;
    if (!sets.has(key)) sets.set(key, []);
    sets.get(key).push(i); return i;
  });
  const meshes = [...sets.values()].map(list => {
    const { g, part, sign } = list[0], a = geoms[g].a, geo = new T.BufferGeometry(), p = D.parts[part], spring = part === 'L11';
    geo.setAttribute('position', spring ? a.position.clone() : a.position); geo.setAttribute('normal', spring ? a.normal.clone() : a.normal); geo.setIndex(a.index);
    const info = new T.InstancedBufferAttribute(new Float32Array(2 * list.length), 2); geo.setAttribute('aInfo', info);
    const mesh = new T.InstancedMesh(geo, material(p), list.length);
    // Mirrored instances: the reflection sits on the mesh, so three.js reverses the winding for the whole batch.
    mesh.scale.y = sign; mesh.frustumCulled = false; mesh.receiveShadow = true; mesh.castShadow = groupOf(p) !== 'fastener';
    mesh.userData = { list, info, group: groupOf(p) };
    list.forEach((i, n) => { i.mesh = mesh; i.n = n; info.setY(n, codes.indexOf(part) % 4); });
    if (spring) springs.push({ geo, base: a, side: list[0].frame.startsWith('left') ? 0 : 3, knee: null, inst: list[0], sign });
    robot.add(mesh); return mesh;
  });
  const massItems = inst.map(i => [D.parts[i.part].mass, i.frame, i.com]);
  const wheelDrop = Math.min(0, ...inst.filter(i => /_wheel$/.test(i.frame)).map(i => i.ex[2]));
  const HOLD = GEO.wheel_radius + GEO.thigh + GEO.shank;               // body height when it is held clear of the floor

  /* The coil runs along local Z from its fixed anchor. Hooks keep their size and the coils between them stretch. */
  function stretch(s) {
    const knee = S.q[s.side + 1]; if (s.knee === knee) return; s.knee = knee;
    const [p, e] = K.springEnds(knee, D.spring.top), dx = e[0] - p[0], dz = e[2] - p[2], L = Math.hypot(dx, dz), L0 = D.spring.length, h = D.spring.hook, k = (L - 2 * h) / (L0 - 2 * h);
    const sn = dx / L, cs = dz / L, V = s.base.position.array, N = s.base.normal.array, v = s.geo.attributes.position.array, n = s.geo.attributes.normal.array;
    for (let i = 0; i < V.length; i += 3) {
      const x = V[i], z0 = V[i + 2], z = z0 < h ? z0 : z0 > L0 - h ? z0 + L - L0 : h + (z0 - h) * k;
      v[i] = p[0] + cs * x + sn * z; v[i + 1] = p[1] + V[i + 1]; v[i + 2] = p[2] - sn * x + cs * z;
      n[i] = cs * N[i] + sn * N[i + 2]; n[i + 1] = N[i + 1]; n[i + 2] = -sn * N[i] + cs * N[i + 2];
    }
    s.geo.attributes.position.needsUpdate = s.geo.attributes.normal.needsUpdate = true; s.geo.boundingSphere = s.geo.boundingBox = null;
    s.length = L;
  }

  /* A selected part that is covered by others is drawn again, faintly, where it is hidden. */
  const ghost = new T.Group(); scene.add(ghost);
  const stamp = { transparent: true, depthWrite: false, stencilWrite: true, stencilRef: 1, stencilZPass: T.ReplaceStencilOp };
  const mask = new T.MeshBasicMaterial({ ...stamp, colorWrite: false, stencilFunc: T.AlwaysStencilFunc, polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -2 });   // marks where it is in plain view
  const veil = new T.MeshBasicMaterial({ ...stamp, color: '#1668d8', opacity: .45, toneMapped: false, depthFunc: T.GreaterDepth, stencilFunc: T.NotEqualStencilFunc });
  function haunt() {
    ghost.clear(); if (!S.sel) return;
    for (const m of meshes) {
      const list = m.userData.list.filter(i => i.part === S.sel.part && (!S.sel.one || S.sel.one === i)); if (!list.length) continue;
      for (const mat of [mask, veil]) { const g = new T.InstancedMesh(m.geometry, mat, list.length); g.scale.copy(m.scale); g.frustumCulled = false; g.renderOrder = mat === mask ? 4 : 5; g.userData = { list, from: m }; ghost.add(g); }
    }
    follow();
  }
  function follow() { for (const g of ghost.children) { g.visible = g.userData.from.visible; g.userData.list.forEach((i, n) => { i.mesh.getMatrixAt(i.n, M4); g.setMatrixAt(n, M4); }); g.instanceMatrix.needsUpdate = true; } }

  let frames;
  function place() {
    frames = S.ground ? K.fk(S.q, true) : K.lift(K.fk(S.q, false), HOLD);
    springs.forEach(stretch);
    for (const i of inst) {
      const { R, t } = frames[i.frame], m = i.m, w = i.w;
      for (let r = 0; r < 3; r++) {
        for (let c = 0; c < 4; c++) w[4 * r + c] = R[3 * r] * m[c] + R[3 * r + 1] * m[4 + c] + R[3 * r + 2] * m[8 + c];
        w[4 * r + 3] += t[r] * 1e3 + i.ex[r] * S.explode;
      }
      const s = i.sign;
      M4.set(w[0], w[1], w[2], w[3], s * w[4], s * w[5], s * w[6], s * w[7], w[8], w[9], w[10], w[11], 0, 0, 0, 1);
      i.mesh.setMatrixAt(i.n, M4);
    }
    for (const m of meshes) { m.instanceMatrix.needsUpdate = true; m.boundingSphere = null; }
    follow();
  }
  const bounds = new Float64Array(6 * inst.length);
  function modelBox() {
    const lo = [Infinity, Infinity, Infinity], hi = [-Infinity, -Infinity, -Infinity];
    for (const i of inst) {
      if (i.part === 'L11') continue;
      const g = geoms[i.g];
      for (let r = 0; r < 3; r++) {
        let a = i.w[4 * r + 3], b = a;
        for (let c = 0; c < 3; c++) { const u = i.w[4 * r + c] * g.lo[c], v = i.w[4 * r + c] * g.hi[c]; a += Math.min(u, v); b += Math.max(u, v); }
        lo[r] = Math.min(lo[r], a); hi[r] = Math.max(hi[r], b); bounds[6 * i.id + r] = a; bounds[6 * i.id + 3 + r] = b;
      }
    }
    return { lo, hi };
  }

  // ---------------------------------------------------------------- floor and contact shadow
  const PLANE = 1500, RES = 1024, floor = new T.Group(); scene.add(floor);
  const rtA = new T.WebGLRenderTarget(RES, RES), rtB = new T.WebGLRenderTarget(RES, RES);
  const under = new T.OrthographicCamera(-PLANE / 2, PLANE / 2, PLANE / 2, -PLANE / 2, 0, 420); under.rotation.x = Math.PI;
  const plate = new T.PlaneGeometry(PLANE, PLANE), uv = plate.attributes.uv; for (let i = 0; i < uv.count; i++) uv.setY(i, 1 - uv.getY(i));
  const contact = new T.Mesh(plate, new T.MeshBasicMaterial({ map: rtA.texture, transparent: true, depthWrite: false, toneMapped: false, opacity: .75 }));
  const cast = new T.Mesh(new T.PlaneGeometry(6000, 6000), new T.ShadowMaterial({ opacity: .07, depthWrite: false })); cast.receiveShadow = true; cast.position.z = -.2;
  contact.renderOrder = -1; cast.renderOrder = -2; floor.add(cast, contact);
  const depth = new T.MeshDepthMaterial({ side: T.DoubleSide, depthTest: false, depthWrite: false }); depth.blending = T.NoBlending; depth.depthTest = depth.depthWrite = true;
  depth.onBeforeCompile = s => { s.fragmentShader = s.fragmentShader.replace(/gl_FragColor = vec4\( vec3\( 1\.0 - fragCoordZ \), opacity \);/, 'float near_ = 1. - fragCoordZ; gl_FragColor = vec4(vec3(0.), near_ * near_ * near_);'); };
  const blurs = [T.HorizontalBlurShader, T.VerticalBlurShader].map(s => { const m = new T.ShaderMaterial(s); m.uniforms = { tDiffuse: { value: null }, h: { value: 0 }, v: { value: 0 } }; m.depthTest = false; m.blending = T.NoBlending; return m; });
  const quadScene = new T.Scene(), quad = new T.Mesh(new T.PlaneGeometry(2, 2)), quadCam = new T.OrthographicCamera(-1, 1, 1, -1, 0, 1); quadCam.up.set(0, 1, 0); quadScene.add(quad); quad.position.z = -.5;
  function groundShadow() {
    const skip = meshes.filter(m => m.visible && !m.castShadow); for (const m of skip) m.visible = false;
    floor.visible = overlays.visible = ghost.visible = false; scene.background = null; scene.overrideMaterial = depth; depth.clippingPlanes = S.axis ? planes : null;
    const a = renderer.getClearAlpha(), auto = renderer.shadowMap.needsUpdate; renderer.setClearAlpha(0); renderer.shadowMap.needsUpdate = false;
    renderer.setRenderTarget(rtA); renderer.clear(); renderer.render(scene, under);
    scene.overrideMaterial = null; scene.background = BACK;
    for (const r of [5, 2]) for (const [n, from, to] of [[0, rtA, rtB], [1, rtB, rtA]]) {
      quad.material = blurs[n]; blurs[n].uniforms.tDiffuse.value = from.texture; blurs[n].uniforms[n ? 'v' : 'h'].value = r / PLANE;
      renderer.setRenderTarget(to); renderer.clear(); renderer.render(quadScene, quadCam);
    }
    renderer.setRenderTarget(null); renderer.setClearAlpha(a); renderer.shadowMap.needsUpdate = auto; floor.visible = overlays.visible = ghost.visible = true; for (const m of skip) m.visible = true;
  }

  // ---------------------------------------------------------------- overlays
  const overlays = new T.Group(); scene.add(overlays);
  const labels = {}, label = (id, cls) => labels[id] = labels[id] || $('labels').appendChild(el('span', { className: cls, hidden: true }));
  const rodGeo = new T.CylinderGeometry(1, 1, 1, 12);                   // along Y
  function rod(color, r) {                                              // solid where visible, faint where parts cover it
    const g = new T.Group();
    for (const seen of [true, false]) { const m = new T.Mesh(rodGeo, new T.MeshBasicMaterial({ color, toneMapped: false, transparent: true, opacity: seen ? 1 : .35, depthTest: seen, depthWrite: false })); m.renderOrder = 10; g.add(m); }
    g.userData.r = r; overlays.add(g); return g;
  }
  const Y = new T.Vector3(0, 1, 0), v3 = new T.Vector3();
  function span(g, a, b) {
    v3.set(b[0] - a[0], b[1] - a[1], b[2] - a[2]); const l = v3.length() || 1e-3; g.quaternion.setFromUnitVectors(Y, v3.divideScalar(l));
    g.position.set((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2); g.scale.set(g.userData.r, l, g.userData.r);
  }
  const axisRods = [];
  for (const [side, s] of [['left', 1], ['right', -1]]) for (const [n, link] of [['hip', 'thigh'], ['knee', 'shank'], ['wheel', 'wheel']])
    axisRods.push({ g: rod('#0c8583', 1.1), frame: side + '_' + link, s, lab: label(side + n, 'axis'), name: `${side === 'left' ? 'Left' : 'Right'} ${n}` });
  const ball = new T.Group(), plumb = rod('#c4452a', .9), foot = rod('#c4452a', 7); overlays.add(ball);
  for (let i = 0; i < 8; i++) {
    const m = new T.Mesh(new T.SphereGeometry(9, 12, 8, (i % 4) * Math.PI / 2, Math.PI / 2, i < 4 ? 0 : Math.PI / 2, Math.PI / 2), new T.MeshBasicMaterial({ color: (i % 4 + (i < 4 ? 0 : 1)) % 2 ? '#ffffff' : '#c4452a', toneMapped: false, transparent: true, depthTest: false }));
    m.renderOrder = 12; ball.add(m);
  }
  const dimRods = [0, 1, 2].map(() => [rod('#3b4c5a', .8), rod('#3b4c5a', .8), rod('#3b4c5a', .8)]), dimLab = ['Length', 'Width', 'Height'].map(n => [n, label(n, 'dim')]), GAP = 28;
  const pins = [];                                                      // [label element, point] for this frame
  let com, size;
  function drawOverlays() {
    pins.length = 0;
    com = K.centreOfMass(frames, massItems); size = K.extents(frames, D.outline);
    const f = S.explode, c = com.com.map(v => v * 1e3), { lo, hi } = size, d = hi.map((v, i) => v - lo[i]);
    for (const a of axisRods) {
      a.g.visible = S.axes; const t = frames[a.frame].t, x = t[0] * 1e3, z = t[2] * 1e3, end = a.s * (150 + 345 * f);
      span(a.g, [x, a.s * 18, z], [x, end, z]); if (S.axes) { a.lab.textContent = a.name; pins.push([a.lab, [x, end + a.s * 6, z]]); } else a.lab.hidden = true;
    }
    ball.visible = plumb.visible = foot.visible = S.com; ball.position.set(...c); span(plumb, [c[0], c[1], floor.position.z], c); span(foot, [c[0], c[1], floor.position.z], [c[0], c[1], floor.position.z + .6]);
    const cl = label('com', 'com'); if (S.com) { cl.textContent = `Centre of mass, ${c[2].toFixed(0)} mm high`; pins.push([cl, [c[0], c[1], c[2] + 16]]); } else cl.hidden = true;
    const on = S.dims && f === 0, x1 = hi[0] + GAP, y1 = hi[1] + GAP, z0 = lo[2], tick = 7;
    const L = [[[lo[0], y1, z0], [hi[0], y1, z0], [0, tick, 0]], [[x1, lo[1], z0], [x1, hi[1], z0], [tick, 0, 0]], [[lo[0], y1, lo[2]], [lo[0], y1, hi[2]], [0, tick, 0]]];
    L.forEach(([a, b, e], i) => {
      const [line, ta, tb] = dimRods[i], off = (p, k) => p.map((v, j) => v + k * e[j]);
      span(line, a, b); span(ta, off(a, -1), off(a, 1)); span(tb, off(b, -1), off(b, 1)); line.visible = ta.visible = tb.visible = on;
      const [n, lab] = dimLab[i]; if (on) { lab.textContent = `${n} ${d[i].toFixed(0)} mm`; pins.push([lab, a.map((v, j) => (v + b[j]) / 2)]); } else lab.hidden = true;
    });
    const axle = (frames.left_wheel.t[0] + frames.right_wheel.t[0]) * 500, lead = c[0] - axle;
    $('n-size').textContent = d.map(v => v.toFixed(0)).join(' x ') + ' mm';
    $('n-mass').textContent = com.mass.toFixed(2) + ' kg'; $('n-com').textContent = c[2].toFixed(1) + ' mm';
    $('n-lead').textContent = `${Math.abs(lead).toFixed(1)} mm ${lead < 0 ? 'behind' : 'ahead of'} the axles`;
  }
  function placeLabels() {
    const w = stage.clientWidth, h = stage.clientHeight, put = [];
    for (const [e, p] of pins) {
      v3.set(...p).project(camera); e.hidden = v3.z > 1; if (e.hidden) continue;
      const bw = e.offsetWidth, bh = e.offsetHeight; let x = (v3.x + 1) / 2 * w - bw / 2, y = (1 - v3.y) / 2 * h - bh / 2;
      x = Math.min(Math.max(x, 4), w - bw - 4); y = Math.min(Math.max(y, 4), h - bh - 4);
      for (let n = 0; n < 8; n++) { const q = put.find(b => Math.abs(b[0] + b[2] / 2 - x - bw / 2) < (b[2] + bw) / 2 && Math.abs(b[1] - y) < bh + 2); if (!q) break; y = q[1] + bh + 3; }
      put.push([x, y, bw]); e.style.transform = `translate(${Math.round(x)}px, ${Math.round(y)}px)`;
    }
  }

  // ---------------------------------------------------------------- camera
  const centre = b => new T.Vector3(...b.lo.map((v, i) => (v + b.hi[i]) / 2));
  let box;
  const orbit = () => { const o = camera.position.clone().sub(controls.target), d = o.length(); return { az: Math.atan2(o.y, o.x), el: Math.asin(Math.max(-1, Math.min(1, o.z / d))), d, t: controls.target.clone() }; };
  const TOP = Math.PI / 2 - 1e-3;
  function aim({ az, el: e, d, t }) {
    e = Math.max(-TOP, Math.min(TOP, e)); controls.target.copy(t);
    camera.position.set(t.x + d * Math.cos(e) * Math.cos(az), t.y + d * Math.cos(e) * Math.sin(az), t.z + d * Math.sin(e)); camera.lookAt(t); dirty = true;
  }
  /* Distance at which the whole model fills the view from a given direction. */
  function fit(az, e) {
    const back = [Math.cos(e) * Math.cos(az), Math.cos(e) * Math.sin(az), Math.sin(e)], right = [-Math.sin(az), Math.cos(az), 0], up = [-Math.sin(e) * Math.cos(az), -Math.sin(e) * Math.sin(az), Math.cos(e)];
    const tv = Math.tan(camera.fov * Math.PI / 360), th = tv * camera.aspect, c = centre(box).toArray(), dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; let d = 0;
    const take = p => { d = Math.max(d, Math.abs(dot(p, right)) / th + dot(p, back), Math.abs(dot(p, up)) / tv + dot(p, back)); };
    for (const { id, part } of inst) if (part !== 'L11') for (let k = 0; k < 8; k++) take([0, 1, 2].map(j => bounds[6 * id + j + 3 * (k >> j & 1)] - c[j]));
    if (S.dims && !S.explode) for (let k = 0; k < 8; k++) take([0, 1, 2].map(j => (k >> j & 1 ? box.hi[j] + 40 : box.lo[j] - 10) - c[j]));
    return d * 1.06;
  }
  /* Apply a change that alters the model size or window shape while keeping the same framing. */
  function keepFraming(change) {
    const o = orbit(), was = fit(o.az, o.el), c = centre(box); change();
    aim({ ...o, d: o.d * fit(o.az, o.el) / was, t: o.t.add(centre(box).sub(c)) });
  }
  const VIEWS = { Front: [0, 4], Rear: [180, 4], Left: [90, 4], Right: [-90, 4], Top: [180, 90], Bottom: [0, -90], Isometric: [45, 35.264] };
  let fly = null, sharp = 2, late = 0;                                   // sharp: pixel ratio limit, lowered on slow devices
  function goto(azd, eld, quick) {
    const az = azd * Math.PI / 180, e = Math.max(-TOP, Math.min(TOP, eld * Math.PI / 180)), to = { az, el: e, d: fit(az, e), t: centre(box) }, from = orbit();
    if (quick || still) return aim(to);
    from.az = az + Math.atan2(Math.sin(from.az - az), Math.cos(from.az - az)); fly = { from, to, t0: performance.now() };
  }
  function resize() {
    const w = stage.clientWidth, h = stage.clientHeight; if (!w || !h) return;
    const set = () => { renderer.setPixelRatio(Math.min(devicePixelRatio || 1, sharp)); renderer.setSize(w, h, false); camera.aspect = w / h; camera.updateProjectionMatrix(); };
    if (box) keepFraming(set); else set();
    dirty = true;
  }

  // ---------------------------------------------------------------- redraw
  let dirty = true, moved = true;
  function refresh() {
    floor.position.z = wheelDrop * S.explode;
    place(); box = modelBox(); drawOverlays(); cutRange(); moved = dirty = true;
    const c = centre(box), r = Math.hypot(...box.hi.map((v, i) => v - box.lo[i])) / 2 + 20, k = sun.shadow.camera;
    sun.target.position.copy(c); sun.position.copy(c).add(v3.set(.62, -.2, 1).normalize().multiplyScalar(r * 2.2)); sun.target.updateMatrixWorld();
    k.left = k.bottom = -r; k.right = k.top = r; k.near = r * .8; k.far = r * 3.6; k.updateProjectionMatrix();
    contact.position.set(c.x, c.y, 0); under.position.set(c.x, c.y, floor.position.z); contact.updateMatrixWorld(); under.updateMatrixWorld();
  }
  function look() {                                                     // materials, visibility and section plane
    const n = AXIS.indexOf(S.axis), on = n >= 0, k = (S.flip ? -1 : 1) * S.keep;
    if (on) { planes[0].normal.set(...[0, 1, 2].map(i => i === n ? k : 0)); planes[0].constant = -k * S.cut; U.cut.value.set(...planes[0].normal.toArray(), planes[0].constant); }
    U.cap.value = on ? 1 : 0;
    for (const m of Object.values(mats)) {
      const side = on ? T.DoubleSide : T.FrontSide, clear = m.userData.shell && S.opacity < 1;
      if (m.side !== side || m.transparent !== clear || !!m.clippingPlanes !== on) { m.side = side; m.transparent = clear; m.depthWrite = !clear; m.clippingPlanes = on ? planes : null; m.alphaToCoverage = on && !clear; m.needsUpdate = true; }
      m.opacity = m.userData.shell ? S.opacity : 1;
    }
    for (const m of meshes) {
      const g = m.userData.group; m.visible = !S.hidden.has(g) && !(g === 'shell' && S.opacity === 0);
      m.castShadow = g !== 'fastener' && !(g === 'shell' && S.opacity < .7);
    }
    for (const m of [mask, veil]) if (!!m.clippingPlanes !== on) { m.clippingPlanes = on ? planes : null; m.side = on ? T.DoubleSide : T.FrontSide; m.needsUpdate = true; }
    follow();
    moved = dirty = true;
  }
  let last = performance.now();
  function tick(now) {
    requestAnimationFrame(tick); const dt = Math.min(.5, (now - last) / 1000); last = now;
    if (tween) {
      const u = Math.min(1, (now - tween.t0) / tween.ms), s = u * u * (3 - 2 * u); S.q = tween.a.map((v, i) => u === 1 ? tween.b[i] : v + (tween.b[i] - v) * s);
      const done = u === 1 && tween.then; if (u === 1) tween = null; if (done) done(); showLegs(); refresh();
    } else if (S.squat) {
      phase += dt / 7; const s = (1 - Math.cos(2 * Math.PI * phase)) / 2;
      for (let i = 0; i < 6; i++) if (i % 3 < 2) S.q[i] = POSES.stand[i % 3] + (POSES.crouch[i % 3] - POSES.stand[i % 3]) * s;
      showLegs(); refresh();
    }
    if (fly) {
      const u = Math.min(1, (now - fly.t0) / 420), s = u * u * (3 - 2 * u), { from: a, to: b } = fly;
      aim({ az: a.az + (b.az - a.az) * s, el: a.el + (b.el - a.el) * s, d: a.d + (b.d - a.d) * s, t: a.t.clone().lerp(b.t, s) }); if (u === 1) fly = null;
    } else if (controls.update(dt)) dirty = true;
    if (!dirty) { late = 0; return; } dirty = false;
    late = dt > .045 ? late + 1 : Math.max(0, late - 1);
    if (late > 15 && sharp > 1 && devicePixelRatio > 1) { sharp -= .5; late = 0; resize(); }
    if (moved) { moved = false; renderer.shadowMap.needsUpdate = true; groundShadow(); renderer.shadowMap.needsUpdate = true; }
    const px = camera.position.distanceTo(controls.target) * 2 * Math.tan(camera.fov * Math.PI / 360) / canvas.height;   // mm per pixel
    U.px.value = px; U.pitch.value = 2 ** Math.max(-1, Math.ceil(Math.log2(7 * px)));                                                  // section hatching stays readable at any zoom
    renderer.render(scene, camera); placeLabels(); api.drawn++;
  }

  // ---------------------------------------------------------------- panel: posture
  let tween = null, phase = 0; const rows = [];
  const NAMES = ['Hip', 'Knee', 'Wheel'], RANGE = [LIM.hip, LIM.knee, LIM.wheel || [-3.14, 3.14]];
  ['Left leg', 'Right leg'].forEach((title, s) => {
    const leg = el('div', { className: 'leg' }, el('h3', { textContent: title }));
    NAMES.forEach((n, j) => {
      const r = el('input', { type: 'range', min: RANGE[j][0], max: RANGE[j][1], step: .01 }), o = el('output'); r.setAttribute('aria-label', `${title}, ${n.toLowerCase()} angle`);
      r.addEventListener('input', () => { stopMotion(); joint(3 * s + j, +r.value); });
      rows.push({ r, o }); leg.append(el('label', { className: 'slider' }, el('span', { textContent: n }), o, r));
    });
    $('legs').append(leg);
  });
  function joint(i, v) {
    const j = i % 3, b = i - j; let msg = '';
    if (j < 2) {                                                        // the shin angle, hip plus knee, has its own stops
      const other = S.q[b + 1 - j], lo = LIM.shin[0] - other, hi = LIM.shin[1] - other, c = Math.min(Math.max(v, lo), hi);
      if (Math.abs(c - v) > 1e-9) msg = `Stopped by the shin angle limit, ${deg(LIM.shin[0])} to ${deg(LIM.shin[1])} from vertical. Move the ${j ? 'hip' : 'knee'} first.`; v = c;
    }
    S.q[i] = v; if (S.mirror) S.q[(i + 3) % 6] = v;
    if (S.mirror && j < 2) S.q[(b + 4 - j) % 6] = S.q[b + 1 - j];
    $('limit').textContent = msg; showLegs(); refresh();
  }
  function showLegs() { rows.forEach(({ r, o }, i) => { r.value = S.q[i]; const t = deg(S.q[i]); o.textContent = t; r.setAttribute('aria-valuetext', t.replace('\u00b0', ' degrees')); }); }
  function stopMotion() { tween = null; if (S.squat) { S.squat = false; squatLabel(); } }
  function squatLabel() { const b = $('squat'); b.textContent = S.squat ? 'Stop slow squat' : 'Start slow squat'; b.setAttribute('aria-pressed', S.squat); $('banner').hidden = !S.squat; }
  function moveTo(p, then) { tween = null; const b = [...p, ...p]; $('limit').textContent = ''; if (still) { S.q = b; showLegs(); refresh(); if (then) then(); } else tween = { a: S.q.slice(), b, t0: performance.now(), ms: 600, then }; }
  for (const [name, id] of [['Stand', 'stand'], ['Crouch', 'crouch'], ['Extended', 'extend']])
    $('poses').append(el('button', { type: 'button', textContent: name, onclick: () => { stopMotion(); moveTo(POSES[id]); } }));
  $('mirror').onchange = e => { S.mirror = e.target.checked; if (S.mirror) { stopMotion(); S.q = [...S.q.slice(0, 3), ...S.q.slice(0, 3)]; showLegs(); refresh(); } };
  $('ground').onchange = e => { S.ground = e.target.checked; keepFraming(refresh); };
  $('squat').onclick = () => { if (S.squat) return stopMotion(); S.squat = true; phase = 0; squatLabel(); moveTo(POSES.stand); };

  // ---------------------------------------------------------------- panel: view, inside, parts, overlays
  for (const [n, [a, e]] of Object.entries(VIEWS)) $('views').append(el('button', { type: 'button', textContent: n, onclick: () => goto(a, e) }));
  $('spin').onchange = e => { S.spin = controls.autoRotate = e.target.checked; };
  $('explode').oninput = e => { S.explode = e.target.value / 100; $('explode-out').textContent = e.target.value + '%'; keepFraming(refresh); };
  $('opacity').oninput = e => { S.opacity = e.target.value / 100; $('opacity-out').textContent = e.target.value + '%'; look(); };
  const AXIS = ['X', 'Y', 'Z'], ALONG = { X: 'front to back', Y: 'left to right', Z: 'height' };
  for (const a of ['', ...AXIS]) $('axis').append(el('button', { type: 'button', textContent: a || 'Off', title: a && `Cut across ${a}, ${ALONG[a]}`, onclick: () => section(a) }));
  function cutRange() {
    const n = AXIS.indexOf(S.axis), r = $('cut'); r.disabled = $('flip').disabled = n < 0;
    if (n >= 0) { r.min = Math.floor(box.lo[n]); r.max = Math.ceil(box.hi[n]); r.value = S.cut; }
    $('cut-name').textContent = n < 0 ? 'Cut position' : `Cut position, ${ALONG[S.axis]}`; $('cut-out').textContent = n < 0 ? '' : `${S.axis} ${S.cut.toFixed(1).replace('-', '\u2212')} mm`;
    r.setAttribute('aria-valuetext', S.cut + ' millimetres');
    [...$('axis').children].forEach((b, i) => b.setAttribute('aria-pressed', ['', ...AXIS][i] === S.axis));
  }
  function section(a) {
    S.axis = a; S.flip = $('flip').checked = false;
    if (a) {
      const n = AXIS.indexOf(a), side = camera.position.toArray()[n] >= centre(box).toArray()[n] ? 1 : -1; S.keep = -side;
      // start through the middle of the hip gear stage, where the reduction is easiest to see
      const gear = inst.find(i => i.frame === (side > 0 ? 'left' : 'right') + '_hip_planet0' && i.part === 'A04') || inst[0];
      S.cut = n === 0 ? 0 : n === 1 ? Math.round(2 * (frames[gear.frame].t[1] * 1e3 + gear.com[1] + gear.ex[1] * S.explode)) / 2 : Math.round(2 * frames.base_link.t[2] * 1e3) / 2;
    }
    cutRange(); look();
  }
  $('cut').oninput = e => { S.cut = +e.target.value; cutRange(); look(); };
  $('flip').onchange = e => { S.flip = e.target.checked; look(); };
  const boxes = {};
  for (const [id, n] of Object.entries(GROUPS)) { const c = boxes[id] = el('input', { type: 'checkbox', checked: true, onchange: () => { S.hidden[c.checked ? 'delete' : 'add'](id); look(); } }); $('groups').append(el('label', { className: 'check' }, c, n)); }
  const all = on => { S.hidden = new Set(on ? [] : Object.keys(GROUPS)); for (const c of Object.values(boxes)) c.checked = on; look(); };
  $('all-on').onclick = () => all(true); $('all-off').onclick = () => all(false);
  for (const [id, n] of Object.entries(GROUPS)) {
    const o = el('optgroup', { label: n }); for (const c of codes) if (groupOf(D.parts[c]) === id) o.append(el('option', { value: c, textContent: `${c}  ${D.parts[c].name}` })); $('find').append(o);
  }
  for (const k of ['axes', 'com', 'dims']) $('show-' + k).onchange = e => { const f = () => { S[k] = e.target.checked; }; if (k === 'dims') keepFraming(f); else f(); drawOverlays(); dirty = true; };

  // ---------------------------------------------------------------- selection
  const grams = kg => kg >= 1 ? (kg).toFixed(2) + ' kg' : (kg * 1e3).toFixed(kg < .01 ? 2 : 1) + ' g';
  const WHERE = { base_link: 'Body', thigh: 'thigh', shank: 'shin', wheel: 'wheel', crank: 'knee drive', bell: 'hip bell crank', rod1: 'drive rod', rod2: 'thigh rod', hip: 'hip drive', knee: 'knee drive' };
  function select(part, one) {
    S.sel = part ? { part, one } : null;
    for (const m of meshes) { const { list, info } = m.userData; list.forEach((i, n) => info.setX(n, part === i.part && (!one || one === i) ? 1 : 0)); info.needsUpdate = true; }
    haunt(); $('card').hidden = !part; $('find').value = part || ''; dirty = true; if (!part) return;
    const p = D.parts[part], [side, rest] = one ? one.frame.split(/_(.*)/) : [];
    const where = !one ? `All ${p.qty} highlighted` : one.frame === 'base_link' ? 'Body' + (one.com[1] > 8 ? ', left side' : one.com[1] < -8 ? ', right side' : '') : `${side === 'left' ? 'Left' : 'Right'} ${/^wheel_/.test(rest) ? 'wheel drive' : WHERE[rest.split('_')[0]] || rest}`;
    $('card-name').textContent = p.name;
    $('card-list').replaceChildren(...[['Part number', part], ['Quantity', p.qty + (p.handed ? ', left and right hand' : '')], ['Material', p.material], ['Source', p.source],
      ['Mass', grams(p.mass) + (p.qty > 1 ? ` each, ${grams(p.mass * p.qty)} in total` : '')], ['Location', p.qty === 1 && !one ? 'Highlighted in the model' : where]].flatMap(([a, b]) => [el('dt', { textContent: a }), el('dd', { textContent: b })]));
  }
  $('find').onchange = e => { const c = e.target.value; if (c) { const g = groupOf(D.parts[c]); S.hidden.delete(g); boxes[g].checked = true; look(); } select(c || null); };
  $('card-close').onclick = () => { select(null); canvas.focus(); };
  const ray = new T.Raycaster(), ptr = new T.Vector2();
  function pick(x, y) {
    ptr.set(2 * x / stage.clientWidth - 1, 1 - 2 * y / stage.clientHeight); camera.updateMatrixWorld(); ray.setFromCamera(ptr, camera);
    for (const m of meshes) m.updateMatrixWorld();
    const hits = ray.intersectObjects(meshes.filter(m => m.visible), false).filter(h => !S.axis || planes[0].distanceToPoint(h.point) >= 0);
    const solid = S.opacity < .7 ? hits.find(h => h.object.userData.group !== 'shell') : null, h = solid || hits[0];       // look through a faded shell
    return h ? h.object.userData.list[h.instanceId] : null;
  }
  let down = null;
  canvas.addEventListener('pointerdown', e => { fly = null; down = e.isPrimary && e.button === 0 ? [e.offsetX, e.offsetY] : null; });
  canvas.addEventListener('pointerup', e => { if (down && Math.hypot(e.offsetX - down[0], e.offsetY - down[1]) < 5) { const i = pick(...down); select(i && i.part, i); } down = null; });
  canvas.addEventListener('wheel', () => { fly = null; }, { passive: true });
  canvas.addEventListener('keydown', e => {
    const o = orbit(), s = Math.PI / 36, k = { ArrowLeft: ['az', -s], ArrowRight: ['az', s], ArrowUp: ['el', s], ArrowDown: ['el', -s] }[e.key];
    if (k) { o[k[0]] += k[1]; } else if (e.key === '+' || e.key === '=') o.d *= .9; else if (e.key === '-') o.d /= .9; else return;
    fly = null; o.d = Math.min(Math.max(o.d, controls.minDistance), controls.maxDistance); aim(o); e.preventDefault();
  });
  addEventListener('keydown', e => { if (e.key === 'Escape' && S.sel) select(null); });
  $('panel-toggle').onclick = e => { const bare = document.body.classList.toggle('bare'); e.target.textContent = bare ? 'Show controls' : 'Hide controls'; e.target.setAttribute('aria-expanded', !bare); resize(); };

  function reset(quick) {
    S = start(); tween = null; controls.autoRotate = false; squatLabel(); $('limit').textContent = '';
    for (const [id, v] of [['spin', false], ['mirror', true], ['ground', true], ['flip', false], ['show-axes', false], ['show-com', false], ['show-dims', false]]) $(id).checked = v;
    for (const c of Object.values(boxes)) c.checked = true;
    $('explode').value = 0; $('opacity').value = 100; $('explode-out').textContent = '0%'; $('opacity-out').textContent = '100%';
    select(null); showLegs(); refresh(); look(); goto(...HOME, quick);
  }
  $('reset').onclick = () => reset(false);

  const api = window.viewer = { get state() { return S; }, get frames() { return frames; }, get com() { return com; }, get size() { return size; }, get box() { return box; },
    data: D, kin: K, inst, geoms, meshes, springs, renderer, camera, controls, pick, select, goto, orbit, aim, drawn: 0, busy: () => !!(tween || fly || dirty) };
  resize(); reset(true); new ResizeObserver(resize).observe(stage);
  canvas.addEventListener('webglcontextrestored', () => { moved = dirty = true; });
  requestAnimationFrame(t => { last = t; tick(t); $('loading').hidden = true; api.ready = true; });
})();
