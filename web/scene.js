// The island and the drone in 3D. Shapes come from the same map and the same CAD parts as the simulator and the video.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { mergeGeometries, toCreasedNormals } from "three/addons/utils/BufferGeometryUtils.js";

const FOG_THINNER = 4;                     // fog is drawn thinner than it is, as in the video, or the drone itself would disappear
const SEE_BLADES_BELOW = 700;              // rpm: slower than this you see blades, faster a disc
const MAP_STEP_M = 4, LONGEST_M = 6000;    // on the map the way flown is drawn in pieces of 4 m
const HAZE = new THREE.Color(0.70, 0.76, 0.82), SUN = new THREE.Vector3(0.653, 0.510, 0.559);
const COLOURS = {
  "carbon": [0.020, 0.020, 0.024], "aluminium": [0.62, 0.65, 0.69], "plastic (ASA, printed)": [0.90, 0.22, 0.03], "plastic (ABS, formed)": [0.86, 0.88, 0.90], "rubber": [0.03, 0.03, 0.03],
  "motor": [0.03, 0.035, 0.045], "propeller": [0.02, 0.02, 0.022], "battery": [0.03, 0.09, 0.28], "electronics": [0.02, 0.16, 0.07], "parachute": [0.75, 0.04, 0.03], "sensor": [0.02, 0.02, 0.03],
  "parcel": [0.50, 0.29, 0.13],
};
const WALLS = [[0.80, 0.74, 0.64], [0.72, 0.58, 0.46], [0.85, 0.83, 0.78], [0.62, 0.66, 0.70], [0.78, 0.66, 0.55], [0.66, 0.48, 0.38], [0.88, 0.86, 0.84]];
const GLASS = [[0.55, 0.62, 0.68], [0.70, 0.72, 0.74], [0.50, 0.55, 0.60]];

/** The same made-up numbers on every visit. */
function dice(seed) {
  return () => { seed = (seed + 0x6D2B79F5) | 0; let t = Math.imul(seed ^ (seed >>> 15), 1 | seed); t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t; return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
}
const colour = c => new THREE.Color(c[0], c[1], c[2]);
const matt = (c, more = {}) => new THREE.MeshLambertMaterial({ color: colour(c), ...more });

function buffer(points, extra = {}) {
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(points, 3));
  for (const [name, [values, size]] of Object.entries(extra)) g.setAttribute(name, new THREE.Float32BufferAttribute(values, size));
  g.computeVertexNormals();
  return g;
}

/** Flat things on the ground are painted one over the other, in order, so they never flicker. */
function paint(scene, outlines, material, order) {
  const shapes = outlines.map(ring => new THREE.Shape(ring.map(p => new THREE.Vector2(p[0], p[1]))));
  const mesh = new THREE.Mesh(new THREE.ShapeGeometry(shapes, 1), material);
  material.depthWrite = false;
  mesh.renderOrder = order - 100;
  mesh.receiveShadow = true;
  scene.add(mesh);
  return mesh;
}

function ribbons(lines, width) {
  const out = [];
  for (const line of lines) for (let i = 1; i < line.length; i++) {
    const [a, b] = [line[i - 1], line[i]], long = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1, x = -(b[1] - a[1]) / long * width / 2, y = (b[0] - a[0]) / long * width / 2;
    out.push([[a[0] - x, a[1] - y], [b[0] - x, b[1] - y], [b[0] + x, b[1] + y], [a[0] + x, a[1] + y]]);
  }
  return out;
}

const disc = (x, y, r, n = 48) => Array.from({ length: n }, (_, i) => [x + r * Math.cos(2 * Math.PI * i / n), y + r * Math.sin(2 * Math.PI * i / n)]);

function buildings(items) {
  const R = dice(3), points = [], uv = [], tint = [];
  for (const b of items) {
    let ring = b.polygon;
    const area = ring.reduce((s, p, i) => { const q = ring[(i + 1) % ring.length]; return s + p[0] * q[1] - q[0] * p[1]; }, 0);
    if (area < 0) ring = [...ring].reverse();
    const h = b.height, choice = h < 30 ? WALLS : GLASS, dim = 0.85 + 0.2 * R(), wall = choice[Math.floor(R() * choice.length)].map(c => c * dim), roof = Array(3).fill(0.42 * (0.7 + 0.5 * R()));
    const floors = Math.max(1, Math.round(h / 3.4)), n = ring.length;
    ring.forEach((p, i) => {
      const q = ring[(i + 1) % n], many = Math.max(1, Math.round(Math.hypot(q[0] - p[0], q[1] - p[1]) / 3));
      points.push(p[0], p[1], -0.4, q[0], q[1], -0.4, q[0], q[1], h, p[0], p[1], -0.4, q[0], q[1], h, p[0], p[1], h);
      uv.push(0, 0.001, many, 0.001, many, floors, 0, 0.001, many, floors, 0, floors);
      for (let k = 0; k < 6; k++) tint.push(...wall);
    });
    for (const t of THREE.ShapeUtils.triangulateShape(ring.map(p => new THREE.Vector2(...p)), [])) for (const i of t) { points.push(ring[i][0], ring[i][1], h); uv.push(0, -1); tint.push(...roof); }
  }
  const material = new THREE.MeshLambertMaterial({ vertexColors: true });
  material.onBeforeCompile = shader => {
    shader.vertexShader = shader.vertexShader.replace("#include <common>", "#include <common>\nattribute vec2 floors; varying vec2 vFloors;").replace("#include <begin_vertex>", "#include <begin_vertex>\nvFloors = floors;");
    // Whole windows. Far away they fade into their average, or they would flicker.
    shader.fragmentShader = shader.fragmentShader.replace("#include <common>", "#include <common>\nvarying vec2 vFloors;").replace("#include <color_fragment>", `#include <color_fragment>
      if (vFloors.y > 0.0) {
        vec2 soft = max(fwidth(vFloors), 1e-4), part = fract(vFloors);
        vec2 inside = smoothstep(vec2(0.22, 0.32) - soft, vec2(0.22, 0.32) + soft, part) * (1.0 - smoothstep(vec2(0.78, 0.80) - soft, vec2(0.78, 0.80) + soft, part));
        float window = mix(inside.x * inside.y, 0.27, smoothstep(0.25, 0.8, max(soft.x, soft.y)));
        diffuseColor.rgb = mix(diffuseColor.rgb, vec3(0.045, 0.085, 0.13), window);
      }`);
  };
  const mesh = new THREE.Mesh(buffer(points, { floors: [uv, 2], color: [tint, 3] }), material);
  mesh.castShadow = mesh.receiveShadow = true;
  return mesh;
}

function trees(scene, places) {
  const R = dice(5), crown = new THREE.IcosahedronGeometry(1, 3), p = crown.attributes.position, v = new THREE.Vector3();
  for (let i = 0; i < p.count; i++) {
    v.fromBufferAttribute(p, i);
    v.multiplyScalar(1 + 0.16 * Math.sin(v.x * 5) * Math.cos(v.y * 4.3) + 0.10 * Math.sin(v.z * 7));
    p.setXYZ(i, v.x, v.y, v.z);
  }
  crown.computeVertexNormals();
  const tops = new THREE.InstancedMesh(crown, matt([1, 1, 1]), places.length), trunk = new THREE.CylinderGeometry(0.12, 0.16, 2.4, 7).rotateX(Math.PI / 2).translate(0, 0, 1.2);
  const stems = new THREE.InstancedMesh(trunk, matt([0.13, 0.08, 0.05]), places.length), leaves = [[0.06, 0.16, 0.04], [0.10, 0.21, 0.05], [0.15, 0.22, 0.06]], m = new THREE.Matrix4(), q = new THREE.Quaternion(), up = new THREE.Vector3(0, 0, 1);
  places.forEach(([x, y], i) => {
    const size = 1.5 + R();
    m.compose(v.set(x, y, 1.6 + size * 0.75), q.setFromAxisAngle(up, R() * 6), new THREE.Vector3(size, size, size * (0.9 + 0.35 * R())));
    tops.setMatrixAt(i, m);
    tops.setColorAt(i, colour(leaves[Math.floor(R() * 3)]));
    stems.setMatrixAt(i, m.makeTranslation(x, y, -0.3));
  });
  for (const o of [tops, stems]) { o.castShadow = o.receiveShadow = true; scene.add(o); }
}

function island(scene, map) {
  const s = map.scenery, white = [0.8, 0.8, 0.78], grass = [0.13, 0.25, 0.055];
  const sea = new THREE.Mesh(new THREE.CircleGeometry(9000, 64), matt([0.020, 0.13, 0.19], { depthWrite: false }));
  sea.position.z = -3;
  sea.renderOrder = -200;
  scene.add(sea);
  const shore = s.shore[0];
  paint(scene, [shore.map(p => [p[0] * 1.10, p[1] * 1.10])], matt([0.045, 0.24, 0.27]), 0);
  paint(scene, [shore.map(p => [p[0] * 1.035, p[1] * 1.035])], matt([0.68, 0.57, 0.40]), 1);
  paint(scene, [shore], matt([0.30, 0.31, 0.165]), 2);
  paint(scene, ribbons(s.road, 13), matt([0.42, 0.41, 0.39]), 3);
  paint(scene, ribbons(s.road, 8), matt([0.075, 0.078, 0.085]), 4);
  const dashes = [];
  for (const line of s.road) {
    const [a, b] = [line[0], line[line.length - 1]], long = Math.hypot(b[0] - a[0], b[1] - a[1]), on = d => [a[0] + (b[0] - a[0]) * d / long, a[1] + (b[1] - a[1]) * d / long];
    for (let k = 0; k < Math.floor(long / 9); k++) dashes.push([on(k * 9 + 2), on(k * 9 + 6)]);
  }
  paint(scene, ribbons(dashes, 0.25), matt(white), 5);
  paint(scene, s.park, matt(grass), 6);
  paint(scene, s.water, matt([0.025, 0.15, 0.20]), 7);
  for (const p of Object.values(map.places)) {
    const pad = p.kind === "pad", { x, y } = p;
    paint(scene, [disc(x, y, pad ? 6 : 4)], matt(pad ? [0.33, 0.34, 0.35] : white), 8);
    paint(scene, [disc(x, y, pad ? 5.4 : 3.5)], matt(pad ? [0.95, 0.35, 0.05] : grass), 9);
    if (!pad) continue;
    paint(scene, [disc(x, y, 4.9)], matt([0.33, 0.34, 0.35]), 10);
    paint(scene, [[-1.5, -0.9, -2, 2], [0.9, 1.5, -2, 2], [-0.9, 0.9, -0.3, 0.3]].map(([a, b, c, d]) => [[x + a, y + c], [x + b, y + c], [x + b, y + d], [x + a, y + d]]), matt(white), 11);
  }
  scene.add(buildings(map.buildings));
  trees(scene, s.tree);
  for (const zone of map.no_fly) {
    const shape = new THREE.Shape(zone.polygon.map(p => new THREE.Vector2(...p))), g = new THREE.ExtrudeGeometry(shape, { depth: 60, bevelEnabled: false });
    scene.add(new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color: colour([0.95, 0.05, 0.04]), transparent: true, opacity: 0.13, depthWrite: false, side: THREE.DoubleSide, fog: false })));
    scene.add(new THREE.LineSegments(new THREE.EdgesGeometry(g), new THREE.LineBasicMaterial({ color: colour([1, 0.1, 0.06]), fog: false })));
  }
}

/** One mesh for each material, and one for each propeller. */
function drone(about, bytes) {
  const root = new THREE.Group(), axles = [], car = about.vehicle, numbers = new Int16Array(bytes);
  const blur = new THREE.MeshBasicMaterial({ color: colour([0.30, 0.33, 0.38]), transparent: true, opacity: 0.36, side: THREE.DoubleSide, depthWrite: false });
  const dead = new THREE.MeshBasicMaterial({ color: colour([1, 0.05, 0.02]), fog: false });
  for (let i = 0; i < car.motors; i++) {
    const a = 2 * Math.PI / car.motors * (i + 0.5), axle = new THREE.Group();
    axle.position.set(car.arm_m * Math.cos(a), car.arm_m * Math.sin(a), car.rotor_height_m);
    axle.disc = new THREE.Mesh(new THREE.RingGeometry(0.02, car.rotor_radius_m, 48), blur);
    axle.mark = new THREE.Mesh(new THREE.TorusGeometry(car.rotor_radius_m + 0.02, 0.007, 8, 48), dead);
    axle.add(axle.disc, axle.mark);
    root.add(axle);
    axles.push(axle);
  }
  for (const part of about.parts) {
    const from = part.from / 2, corners = Float32Array.from(numbers.subarray(from, from + part.count), n => n / 32767 * about.span);
    const g = toCreasedNormals(buffer(corners), Math.PI / 6), shiny = ["aluminium", "motor"].includes(part.material);
    const mesh = new THREE.Mesh(g, new THREE.MeshStandardMaterial({ color: colour(COLOURS[part.material]), roughness: shiny ? 0.35 : 0.5, metalness: shiny ? 0.6 : 0, side: THREE.DoubleSide }));
    if (part.rotor < 0) root.add(mesh);
    else { axles[part.rotor].add(mesh); axles[part.rotor].blades = mesh; }
  }
  return { root, axles };
}

function parachute(car) {
  const r = Math.sqrt(2 * car.mass_kg * 9.81 / (1.225 * car.parachute_descent_ms ** 2 * 1.4) / Math.PI), gores = 16, rings = 8, high = 2.1, group = new THREE.Group(), at = (i, j) => {
    const a = (12 + 80 * i / rings) * Math.PI / 180, b = 2 * Math.PI * j / gores / 4, bulge = 1 + 0.05 * Math.abs(Math.sin(Math.PI * j / 4)) * Math.sin(a);
    return [r * Math.sin(a) * bulge * Math.cos(b), r * Math.sin(a) * bulge * Math.sin(b), high + r * 0.85 * Math.cos(a)];
  };
  const points = [], tint = [], lines = [];
  for (let i = 0; i < rings; i++) for (let j = 0; j < gores * 4; j++) {
    points.push(...at(i, j), ...at(i + 1, j), ...at(i + 1, j + 1), ...at(i, j), ...at(i + 1, j + 1), ...at(i, j + 1));
    const c = Math.floor(j / 4) % 2 ? [0.9, 0.9, 0.9] : [0.85, 0.06, 0.03];
    for (let k = 0; k < 6; k++) tint.push(...c);
  }
  for (let j = 0; j < gores; j++) lines.push(0, 0, 0.12, r * Math.cos(2 * Math.PI * j / gores), r * Math.sin(2 * Math.PI * j / gores), high);
  group.add(new THREE.Mesh(buffer(points, { color: [tint, 3] }), new THREE.MeshLambertMaterial({ vertexColors: true, side: THREE.DoubleSide })));
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(lines, 3));
  group.add(new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: 0xdddddd })));
  return group;
}

/** Short lines that drift with the simulated wind around the drone. */
class Streaks {
  constructor(count = 150, box = 26) {
    const R = dice(11);
    this.box = box;
    this.places = Array.from({ length: count }, () => [R() * box, R() * box, R() * box]);
    this.lines = new THREE.LineSegments(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0, fog: false }));
    this.lines.geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(count * 6), 3));
    this.lines.frustumCulled = false;
  }
  pose(at, wind, dt) {
    const speed = Math.hypot(...wind), a = this.lines.geometry.attributes.position, b = this.box;
    this.lines.material.opacity = Math.min(0.55, Math.max(0, (speed - 1) / 10));
    this.lines.visible = speed > 1;
    this.places.forEach((p, i) => {
      const c = [0, 1, 2].map(k => { p[k] += wind[k] * dt; const corner = at[k] - b / 2; return corner + (((p[k] - corner) % b) + b) % b; });
      a.setXYZ(2 * i, c[0] - wind[0] * 0.07, c[1] - wind[1] * 0.07, c[2] - wind[2] * 0.07);
      a.setXYZ(2 * i + 1, c[0] + wind[0] * 0.07, c[1] + wind[1] * 0.07, c[2] + wind[2] * 0.07);
    });
    a.needsUpdate = true;
  }
}

export class Scene {
  static async create(canvas, home) {
    const get = async (name, how) => { const r = await fetch(name); if (!r.ok) throw new Error(`${name}: ${r.status}`); return r[how](); };
    const [map, about, bytes] = await Promise.all([get("district.json", "json"), get("drone.json", "json"), get("drone.bin", "arrayBuffer"), document.fonts.load("700 40px B612").catch(() => {})]);
    return new Scene(canvas, home, map, about, bytes);
  }

  constructor(canvas, home, map, about, bytes) {
    this.canvas = canvas;
    const r = this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    r.setPixelRatio(Math.min(devicePixelRatio, 2));
    r.toneMapping = THREE.AgXToneMapping;
    r.toneMappingExposure = 1.5;
    r.shadowMap.enabled = true;
    r.shadowMap.autoUpdate = false;        // the city does not move: its shadows are drawn once
    r.shadowMap.needsUpdate = true;
    const s = this.scene = new THREE.Scene();
    s.fog = new THREE.FogExp2(HAZE, 1 / 6000);
    this.sky = new THREE.Mesh(new THREE.SphereGeometry(8000, 32, 24), new THREE.ShaderMaterial({
      side: THREE.BackSide, depthWrite: false, fog: false, uniforms: { fog: { value: 0 }, haze: { value: HAZE } },
      vertexShader: "varying vec3 where; void main() { where = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }",
      fragmentShader: `uniform float fog; uniform vec3 haze; varying vec3 where;
        void main() {
          float up = normalize(where).z;
          vec3 c = mix(vec3(0.72, 0.80, 0.86), vec3(0.36, 0.52, 0.74), smoothstep(0.0, 0.16, up));
          c = mix(c, vec3(0.16, 0.27, 0.48), smoothstep(0.16, 0.75, up));
          gl_FragColor = vec4(mix(mix(haze, c, smoothstep(-0.02, 0.05, up)), haze, fog), 1.0);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
        }`,
    }));
    this.sky.renderOrder = -300;
    s.add(this.sky);
    this.hemisphere = new THREE.HemisphereLight(colour([0.62, 0.74, 0.95]), colour([0.30, 0.28, 0.20]), 1.5);
    this.sun = new THREE.DirectionalLight(colour([1.0, 0.90, 0.76]), 3.6);
    this.sun.position.copy(SUN).multiplyScalar(900);
    this.sun.castShadow = true;
    const side = Math.min(r.capabilities.maxTextureSize, 4096), c = this.sun.shadow.camera;
    this.sun.shadow.mapSize.set(side, side);
    [c.left, c.right, c.bottom, c.top, c.near, c.far] = [-560, 560, -560, 560, 200, 1700];
    this.sun.shadow.normalBias = 0.6;
    s.add(this.hemisphere, this.sun);
    island(s, map);

    this.drone = drone(about, bytes);
    s.add(this.drone.root);
    this.chute = parachute(about.vehicle);
    s.add(this.chute);
    this.shade = new THREE.Mesh(new THREE.CircleGeometry(1, 32), new THREE.ShaderMaterial({
      transparent: true, depthWrite: false, uniforms: { strength: { value: 0 } },
      vertexShader: "varying vec2 p; void main() { p = position.xy; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }",
      fragmentShader: "uniform float strength; varying vec2 p; void main() { gl_FragColor = vec4(0.0, 0.0, 0.0, strength * (1.0 - smoothstep(0.35, 1.0, length(p)))); }",
    }));
    this.marker = new THREE.Sprite(new THREE.SpriteMaterial({ map: dot(), sizeAttenuation: false, depthTest: false, fog: false, transparent: true }));
    this.marker.scale.setScalar(0.035);
    this.marker.renderOrder = 20;
    this.hits = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0x5cc8eb, size: 6, sizeAttenuation: false, depthTest: false, transparent: true, opacity: 0.9, fog: false }));
    this.hits.frustumCulled = false;
    this.hits.renderOrder = 19;
    this.streaks = new Streaks();
    this.names = new THREE.Group();
    for (const [name, p] of Object.entries(map.places)) this.names.add(label(name, p.x, p.y));
    s.add(this.names);
    s.add(this.shade, this.marker, this.hits, this.streaks.lines);
    this.balloons = new THREE.Group();
    this.lines = new THREE.Group();
    s.add(this.balloons, this.lines);

    this.camera = new THREE.PerspectiveCamera(42, 1, 0.3, 9000);
    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, canvas);
    Object.assign(this.controls, { enableDamping: true, enablePan: false, minDistance: 1.6, maxDistance: 60, maxPolarAngle: Math.PI * 0.62 });
    this.controls.addEventListener("start", () => { this.held = true; });
    this.at = new THREE.Vector3(home[0], home[1], 0.2);
    this.home = home;
    this.heading = 0.7;
    this.reset();
    this.look("follow");
  }

  reset() {
    this.balloons.clear();
    for (const o of this.lines?.children ?? []) o.geometry.dispose();
    this.lines.clear();
    this.planned = null;
    this.path = [];
    this.drawn = null;
    this.trail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x5cc8eb, fog: false }));
    this.trail.frustumCulled = false;
    this.flown = new THREE.InstancedMesh(new THREE.CylinderGeometry(1, 1, 1, 6).rotateX(Math.PI / 2), overlay(0x5cc8eb, 1), LONGEST_M / MAP_STEP_M);
    this.flown.count = 0;
    this.flown.frustumCulled = false;
    this.flown.renderOrder = 16;
    this.lines.add(this.trail, this.flown);
    this.held = false;
    this.chute.visible = this.hits.visible = false;
    for (const a of this.drone.axles) a.mark.visible = a.disc.visible = false;
    this.drone.root.position.set(this.home[0], this.home[1], 0.2);
    this.drone.root.quaternion.setFromAxisAngle(new THREE.Vector3(0, 0, 1), 0.7);
  }

  look(how) {
    this.mode = how;
    this.held = false;
    const map = how === "map";
    Object.assign(this.controls, { minDistance: map ? 200 : 1.6, maxDistance: map ? 2500 : 60, maxPolarAngle: map ? 1.35 : Math.PI * 0.62 });
    if (map) {
      const wide = Math.max(1, 1.25 / this.camera.aspect);
      this.controls.target.set(0, 0, 0);
      this.camera.position.set(-420 * wide, -1050 * wide, 1050 * wide);
    } else {
      this.controls.target.copy(this.at);
      this.camera.position.copy(this.at).add(this.behind());
    }
  }

  /** Where the camera hangs while nobody turns it: behind, to the left and above. */
  behind() {
    const c = Math.cos(this.heading), s = Math.sin(this.heading), far = this.camera.aspect < 1.2 ? 1.25 : 1;
    return new THREE.Vector3((-4.4 * c - 1.9 * s) * far, (-4.4 * s + 1.9 * c) * far, 1.7 * far);
  }

  route(legs) {
    if (this.planned) return;
    this.planned = legs;
    for (const leg of legs) {
      const points = leg.map(p => new THREE.Vector3(p[0], p[1], 40));
      const near = new THREE.Line(new THREE.BufferGeometry().setFromPoints(points), new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.5, fog: false }));
      const far = new THREE.Mesh(mergeGeometries(points.slice(1).map((q, i) => new THREE.TubeGeometry(new THREE.LineCurve3(points[i], q), 1, 2, 6))), overlay(0xffffff, 0.8));
      far.renderOrder = 15;
      near.near = far.far = true;
      this.lines.add(near, far);
    }
  }

  balloon({ x, y, low_m: low, high_m: high, radius_m: r }) {
    const g = new THREE.SphereGeometry(1, 48, 24).toNonIndexed(), tint = [];
    for (let i = 0; i < g.attributes.position.count; i += 3) {
      const u = (g.attributes.uv.getX(i) + g.attributes.uv.getX(i + 1) + g.attributes.uv.getX(i + 2)) / 3, c = Math.floor(u * 12) % 2 ? [0.92, 0.92, 0.90] : [0.95, 0.42, 0.02];
      tint.push(...c, ...c, ...c);
    }
    g.setAttribute("color", new THREE.Float32BufferAttribute(tint, 3));
    g.rotateX(Math.PI / 2).scale(r, r, (high - low) / 2).translate(x, y, (low + high) / 2);
    const rope = new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(x, y, 0), new THREE.Vector3(x, y, low)]), new THREE.LineBasicMaterial({ color: 0xffffff }));
    this.balloons.add(new THREE.Mesh(g, new THREE.MeshLambertMaterial({ vertexColors: true })), rope);
  }

  seen(points) {
    const xyz = [];
    for (let i = 0; i < points.length; i += 2) xyz.push(points[i], points[i + 1], this.at.z);
    this.hits.geometry.dispose();
    this.hits.geometry = new THREE.BufferGeometry();
    this.hits.geometry.setAttribute("position", new THREE.Float32BufferAttribute(xyz, 3));
    this.hits.visible = xyz.length > 0;
  }

  pose({ a, b, k, at }, dt) {
    const mix = name => a[at[name]] + (b[at[name]] - a[at[name]]) * k, get = name => b[at[name]], root = this.drone.root;
    const before = this.at.clone();
    this.at.set(mix("x"), mix("y"), mix("z"));
    root.position.copy(this.at);
    root.quaternion.set(a[at.qx], a[at.qy], a[at.qz], a[at.qw]).slerp(new THREE.Quaternion(get("qx"), get("qy"), get("qz"), get("qw")), k);
    this.drone.axles.forEach((axle, i) => {
      const fast = get("rpm" + i) > SEE_BLADES_BELOW;
      axle.disc.visible = fast;
      axle.blades.visible = !fast;
      axle.blades.rotation.z = mix("turns" + i) * 2 * Math.PI;
      axle.mark.visible = get("motor" + i) < 0.5;
    });
    const wind = [get("windx"), get("windy"), get("windz")], open = mix("chute"), height = Math.max(0, get("height") - 0.2);
    this.chute.visible = open > 0.01;
    if (open > 0.01) {
      this.chute.position.set(0, 0, 0.09).applyQuaternion(root.quaternion).add(this.at);
      const fall = new THREE.Vector3(wind[0] - get("vx"), wind[1] - get("vy"), wind[2] - get("vz"));
      if (fall.length() > 0.5) this.chute.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), fall.normalize());
      this.chute.scale.set(Math.max(0.12, open), Math.max(0.12, open), 0.75 + 0.25 * open);
    }
    this.shade.position.set(this.at.x - SUN.x / SUN.z * height, this.at.y - SUN.y / SUN.z * height, this.at.z - 0.2 - height + 0.03);
    this.shade.scale.setScalar(0.75 + height * 0.012);
    this.shade.material.uniforms.strength.value = 0.6 / (1 + height * 0.05);
    this.streaks.pose([this.at.x, this.at.y, this.at.z], wind, dt);

    const sight = get("visibility"), thick = sight > 500 ? 0 : 1 / Math.max(3, sight);
    this.scene.fog.density = Math.max(1 / 6000, 2.2 * thick / FOG_THINNER);
    this.sky.material.uniforms.fog.value = Math.min(1, Math.max(0, thick * 40 - 0.3));
    this.sun.intensity = 3.6 * (1 - 0.75 * this.sky.material.uniforms.fog.value);

    const end = this.path[this.path.length - 1];
    if (!end || end.distanceTo(this.at) > 0.6) {
      this.path.push(this.at.clone());
      this.trail.geometry.dispose();
      this.trail.geometry = new THREE.BufferGeometry().setFromPoints(this.path);
    }
    const from = this.drawn, long = from ? from.distanceTo(this.at) : 0;
    if (!from) this.drawn = this.at.clone();
    else if (long > MAP_STEP_M && this.flown.count < this.flown.instanceMatrix.count) {
      const turn = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 0, 1), this.at.clone().sub(from).normalize());
      this.flown.setMatrixAt(this.flown.count++, new THREE.Matrix4().compose(from.clone().lerp(this.at, 0.5), turn, new THREE.Vector3(2.6, 2.6, long + 1)));
      this.flown.instanceMatrix.needsUpdate = true;
      this.drawn = this.at.clone();
    }
    if (this.mode === "follow") {
      const step = this.at.clone().sub(before);
      if (step.length() < 60) this.camera.position.add(step);
      this.controls.target.copy(this.at);
      const v = Math.hypot(get("vx"), get("vy"));
      if (v > 1.5) {
        const to = Math.atan2(get("vy"), get("vx")), off = ((to - this.heading + Math.PI) % (2 * Math.PI) + 2 * Math.PI) % (2 * Math.PI) - Math.PI;
        this.heading += off * Math.min(1, dt * 0.35);
      }
      if (!this.held) this.camera.position.lerp(this.at.clone().add(this.behind()), Math.min(1, 0.02 + dt));
    }
  }

  render() {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight, size = this.renderer.getSize(new THREE.Vector2());
    if (w && h && (size.x !== w || size.y !== h)) {
      const first = this.camera.aspect === 1;
      this.renderer.setSize(w, h, false);
      this.camera.aspect = w / h;
      this.camera.updateProjectionMatrix();
      if (first || !this.held) this.look(this.mode);
    }
    this.controls.update();
    const map = this.mode === "map";
    this.marker.visible = this.names.visible = this.flown.visible = map;
    this.trail.visible = !map;
    for (const o of this.lines.children) if (o.near || o.far) o.visible = map === Boolean(o.far);
    this.marker.position.copy(this.at);
    this.sky.position.copy(this.camera.position);
    this.renderer.render(this.scene, this.camera);
  }
}

function dot() {
  const c = Object.assign(document.createElement("canvas"), { width: 64, height: 64 }), g = c.getContext("2d");
  g.beginPath(); g.arc(32, 32, 22, 0, 7); g.fillStyle = "#ff5c48"; g.fill(); g.lineWidth = 8; g.strokeStyle = "#fff"; g.stroke();
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  return t;
}

/** Drawn over everything, so a tower cannot hide it on the map. */
const overlay = (c, opacity) => new THREE.MeshBasicMaterial({ color: c, transparent: true, opacity, fog: false, depthTest: false, depthWrite: false });

/** The name of a place, for the map. */
function label(name, x, y) {
  const c = document.createElement("canvas"), g = c.getContext("2d"), font = "700 40px B612, sans-serif", high = 64;
  g.font = font;
  c.width = Math.ceil(g.measureText(name).width) + 36;
  c.height = high;
  g.font = font;
  g.textBaseline = "middle";
  g.fillStyle = "rgba(13, 20, 29, 0.78)";
  g.beginPath(); g.roundRect(0, 0, c.width, high, 14); g.fill();
  g.fillStyle = "#fff";
  g.fillText(name, 18, high / 2 + 3);
  const map = new THREE.CanvasTexture(c);
  map.colorSpace = THREE.SRGBColorSpace;
  const o = new THREE.Sprite(new THREE.SpriteMaterial({ map, sizeAttenuation: false, depthTest: false, fog: false, transparent: true }));
  o.center.set(0.5, -0.6);
  o.scale.set(0.026 * c.width / high, 0.026, 1);
  o.position.set(x, y, 0);
  o.renderOrder = 18;
  return o;
}
