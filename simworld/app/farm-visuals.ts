// @ts-nocheck
import * as T from 'three';
import { RGBELoader } from 'three/addons/loaders/RGBELoader.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { plants, obstacles } from './dynamics.mjs';
import { createCropVisuals } from './crop-visuals';
import { WHEEL_LAYOUT, FARM_BOUNDS } from './vehicle-config.mjs';
import { SENSOR_CONFIG } from './sensor-config.mjs';

// Visual detail is independent from the existing fixed-step simulation.
export function createFarmVisuals(scene, renderer) {
  let seed = 4271, disposed = false;
  const random = () => { seed = (Math.imul(seed, 1664525) + 1013904223) >>> 0; return seed / 4294967296; };
  const textures = new Set(), materialCache = new Map();
  const loader = new T.TextureLoader();
  const loadTexture = (name, color = false) => {
    const texture = loader.load('/assets/farm/' + name);
    texture.wrapS = texture.wrapT = T.RepeatWrapping;
    texture.anisotropy = Math.min(renderer.capabilities.getMaxAnisotropy(), 8);
    if (color) texture.colorSpace = T.SRGBColorSpace;
    textures.add(texture); return texture;
  };
  const soilColor = loadTexture('soil-color.jpg', true);
  const soilNormal = loadTexture('soil-normal.jpg');
  const soilRough = loadTexture('soil-roughness.jpg');
  const groundMaterial = new T.MeshStandardMaterial({
    map: soilColor, normalMap: soilNormal, normalScale: new T.Vector2(.65, .65),
    roughnessMap: soilRough, roughness: 1, metalness: 0, vertexColors: true,
  });
  const surface = (color, roughness = .75, metalness = 0) => {
    const key = color + roughness + metalness;
    if (!materialCache.has(key)) materialCache.set(key, new T.MeshStandardMaterial({ color, roughness, metalness }));
    return materialCache.get(key);
  };
  const add = (geometry, material, x, y, z, parent = scene, shadow = true) => {
    const mesh = new T.Mesh(geometry, material); mesh.position.set(x, y, z);
    mesh.castShadow = shadow; mesh.receiveShadow = true; parent.add(mesh); return mesh;
  };
  const box = (w, h, d, material, x, y, z, parent = scene) => add(new T.BoxGeometry(w, h, d), material, x, y, z, parent);
  const rounded = (w, h, d, radius, material, x, y, z, parent = scene) => add(new RoundedBoxGeometry(w, h, d, 2, radius), material, x, y, z, parent);
  const cylinder = (r1, r2, h, material, x, y, z, parent = scene, segments = 12) => add(new T.CylinderGeometry(r1, r2, h, segments), material, x, y, z, parent);
  const segment = (a, b, radius, material, parent = scene) => {
    const p = new T.Vector3(...a), q = new T.Vector3(...b), v = q.clone().sub(p);
    const mesh = cylinder(radius, radius, v.length(), material, ...p.clone().add(q).multiplyScalar(.5).toArray(), parent, 8);
    mesh.quaternion.setFromUnitVectors(new T.Vector3(0, 1, 0), v.normalize()); return mesh;
  };
  const instanced = (geometry, material, records, shadow = true) => {
    const mesh = new T.InstancedMesh(geometry, material, records.length), dummy = new T.Object3D();
    records.forEach((r, i) => {
      dummy.position.set(...r.p); dummy.rotation.set(...(r.r || [0, 0, 0])); dummy.scale.set(...(r.s || [1, 1, 1]));
      if (r.q) dummy.quaternion.copy(r.q);
      dummy.updateMatrix(); mesh.setMatrixAt(i, dummy.matrix);
      if (r.c) mesh.setColorAt(i, new T.Color(r.c));
    });
    mesh.castShadow = shadow; mesh.receiveShadow = true; mesh.computeBoundingSphere(); scene.add(mesh); return mesh;
  };

  // Subtle continuous ground relief. Meter-scaled UVs avoid stretched texture.
  const terrain = new T.PlaneGeometry(360, 360, 220, 220); terrain.rotateX(-Math.PI / 2);
  const pos = terrain.attributes.position, uv = terrain.attributes.uv, colors = [];
  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i), z = pos.getZ(i);
    const field = Math.abs(x) < 18.2 && Math.abs(z) < 19.5;
    const height = -.045 + Math.sin(x * 2.1) * Math.cos(z * 1.7) * .018;
    pos.setY(i, height); uv.setXY(i, x / 3, z / 3);
    const tint = new T.Color(field ? '#a39984' : '#c0b6a3');
    const shade = .94 + .06 * Math.sin(x * .38 + z * .15);
    tint.multiplyScalar(shade); colors.push(tint.r, tint.g, tint.b);
  }
  terrain.setAttribute('color', new T.Float32BufferAttribute(colors, 3)); terrain.computeVertexNormals();
  const ground = add(terrain, groundMaterial, 0, 0, 0, scene, false); ground.name = 'PBR soil';

  // Narrow soil ridges and darker paired wheel ruts in the headlands.
  const ridgeMat = groundMaterial.clone(); ridgeMat.vertexColors = false; ridgeMat.color.set('#aa9b82');
  for (let x = -16.8; x < 16.9; x += 2.4) {
    const g = new T.PlaneGeometry(.72, 38, 8, 90); g.rotateX(-Math.PI / 2);
    for (let i = 0; i < g.attributes.position.count; i++) {
      const px = g.attributes.position.getX(i), pz = g.attributes.position.getZ(i);
      g.attributes.position.setY(i, .025 * Math.cos(px / .36 * Math.PI / 2));
      g.attributes.uv.setXY(i, (x + px) / 3, pz / 3);
    }
    g.computeVertexNormals(); add(g, ridgeMat, x, -.01, 0, scene, false);
  }
  const rutMat = groundMaterial.clone(); rutMat.vertexColors = false; rutMat.color.set('#80776a');
  for (const z of [-24.4, -22, 22, 24.4]) {
    const g = new T.PlaneGeometry(37, .29); g.rotateX(-Math.PI / 2);
    for (let i = 0; i < 4; i++) g.attributes.uv.setXY(i, g.attributes.position.getX(i) / 3, (z + g.attributes.position.getZ(i)) / 3);
    add(g, rutMat, 0, -.004, z, scene, false);
  }

  // Fine surface variation on cotton fibers and vehicle dust, not a flat white ball.
  const fiberData = new Uint8Array(128 * 128 * 4);
  for (let i = 0; i < fiberData.length; i += 4) {
    const n = 180 + random() * 75; fiberData[i] = fiberData[i + 1] = fiberData[i + 2] = n; fiberData[i + 3] = 255;
  }
  const fiberTexture = new T.DataTexture(fiberData, 128, 128); fiberTexture.wrapS = fiberTexture.wrapT = T.RepeatWrapping; fiberTexture.needsUpdate = true; textures.add(fiberTexture);
  const crops = createCropVisuals(scene, plants, fiberTexture);

  // Small gravel and dry roadside vegetation are instanced, keeping draw calls bounded.
  const gravel = [], grass = [];
  for (let i = 0; i < 1800; i++) {
    const x = (random() - .5) * 63, z = (random() - .5) * 64;
    if (Math.abs(x) < 18 && Math.abs(z) < 19) continue;
    const s = .013 + random() * .035;
    gravel.push({ p: [x, -.01 + s * .4, z], s: [s, s * .7, s * 1.2], r: [random(), random(), random()], c: ['#766e5f', '#a2947c', '#5f5b50'][i % 3] });
  }
  instanced(new T.IcosahedronGeometry(1, 0), surface('#ffffff'), gravel, false);
  const grassGeo = new T.BufferGeometry(); grassGeo.setAttribute('position', new T.Float32BufferAttribute([-.025, 0, 0, .025, 0, 0, .06, .42, -.06], 3)); grassGeo.computeVertexNormals();
  for (let i = 0; i < 4500; i++) {
    const z = (random() - .5) * 94, x = (random() < .5 ? -1 : 1) * (61 + random() * 11);
    grass.push({ p: [x, -.015, z], s: [1, .3 + random() * 1.5, 1], r: [0, random() * 6.28, (random() - .5) * .4], c: ['#7d7b49', '#9b9160', '#635f38', '#b8a16b'][i % 4] });
  }
  instanced(grassGeo, new T.MeshStandardMaterial({ color: '#ffffff', roughness: 1, side: T.DoubleSide }), grass, false);

  const workshopStart=scene.children.length;
  // Galvanized workshop: corrugated walls, gable roof, concrete footing and doors.
  const galvanized = surface('#9daba9', .47, .65), roofMat = surface('#687779', .63, .45), concrete = surface('#88877c', .98);
  box(7.5, .18, 8.7, concrete, -23, .06, 13);
  box(7, 4.1, 8, galvanized, -23, 2.12, 13);
  for (const side of [-1, 1]) {
    const roof = box(4.15, .075, 8.8, roofMat, -23 + side * 1.82, 4.65, 13); roof.rotation.z = -side * .4;
    for (let j = 0; j < 29; j++) {
      const rib = box(4.15, .035, .045, galvanized, -23 + side * 1.82, 4.705, 8.7 + j * .31); rib.rotation.z = -side * .4;
    }
  }
  const gableShape = new T.Shape(); gableShape.moveTo(-3.5, 0); gableShape.lineTo(3.5, 0); gableShape.lineTo(0, 1.45); gableShape.closePath();
  for (const z of [8.99, 17.01]) add(new T.ShapeGeometry(gableShape), new T.MeshStandardMaterial({ color: '#95a29f', roughness: .6, metalness: .5, side: T.DoubleSide }), -23, 4.1, z);
  const ribRecords = [];
  for (let i = 0; i < 30; i++) for (const z of [8.98, 17.02]) ribRecords.push({ p: [-26.4 + i * .235, 2.05, z], s: [.035, 4.05, .04] });
  for (let i = 0; i < 33; i++) for (const x of [-26.52, -19.48]) ribRecords.push({ p: [x, 2.05, 9.1 + i * .24], s: [.04, 4.05, .035] });
  instanced(new T.BoxGeometry(1, 1, 1), galvanized, ribRecords);
  box(3.1, 3.05, .09, surface('#3c4848', .7, .35), -23, 1.55, 17.1);
  for (let y = .22; y < 3.06; y += .16) box(3.02, .02, .035, galvanized, -23, y, 17.17);
  box(.13, .04, .05, surface('#afb4ae', .4, .8), -22.1, 1.3, 17.22);
  box(1.2, .8, .06, surface('#526667', .2, .25), -25.15, 2.4, 17.07);
  box(.04, .8, .08, galvanized, -25.15, 2.4, 17.11);
  box(1.2, .04, .08, galvanized, -25.15, 2.4, 17.11);

  const relocate=(start,id,oldX,oldZ)=>{
    const spec=obstacles.find(o=>o.id===id),group=new T.Group();group.name=id;group.position.set(spec.x,0,spec.z);
    for(const object of scene.children.slice(start)){object.position.x-=oldX;object.position.z-=oldZ;group.add(object);}
    scene.add(group);
  };
  relocate(workshopStart,'workshop',-23,13);
  const tankStart=scene.children.length;
  // Tank and ladder use a shared relocated collision origin.
  cylinder(2.5, 2.5, 5.4, galvanized, 23, 2.7, 13, scene, 48);
  add(new T.ConeGeometry(2.64, 1.35, 48), roofMat, 23, 6.06, 13);
  for (let y = .2; y < 5.5; y += .22) { const ring = add(new T.TorusGeometry(2.51, .018, 4, 64), galvanized, 23, y, 13); ring.rotation.x = Math.PI / 2; }
  for (const x of [22.66, 23.34]) segment([x, .2, 15.64], [x, 5.8, 15.64], .025, galvanized);
  for (let y = .35; y < 5.8; y += .32) segment([22.66, y, 15.64], [23.34, y, 15.64], .02, galvanized);
  relocate(tankStart,'tank',23,13);
  obstacles.slice(2).forEach((o, i) => {
    const g = new T.SphereGeometry(o.r, 12, 9);
    for (let v = 0; v < g.attributes.position.count; v++) {
      const p = new T.Vector3().fromBufferAttribute(g.attributes.position, v);
      p.multiplyScalar(.85 + .14 * Math.sin(p.x * 5 + p.y * 2) * Math.cos(p.z * 4)); g.attributes.position.setXYZ(v, p.x, p.y * .72, p.z);
    }
    g.computeVertexNormals(); const stone = surface(['#8c8a7e', '#7d7d71', '#919081'][i], .95);
    stone.normalMap = soilNormal; stone.normalScale = new T.Vector2(.35, .35); add(g, stone, o.x, o.r * .48, o.z);
  });
  const posts = [], wire = surface('#777b71', .7, .6);
  for (let z = -FARM_BOUNDS.halfDepth; z <= FARM_BOUNDS.halfDepth; z += 4) for (const x of [-FARM_BOUNDS.halfWidth, FARM_BOUNDS.halfWidth]) posts.push({ p: [x, .58, z], s: [.095, 1.16, .095] });
  for (let x = -60; x <= 60; x += 4) for (const z of [-FARM_BOUNDS.halfDepth, FARM_BOUNDS.halfDepth]) posts.push({ p: [x, .58, z], s: [.095, 1.16, .095] });
  instanced(new T.BoxGeometry(1, 1, 1), surface('#898579'), posts);
  for (const y of [.35, .72, 1.03]) {
    for (const x of [-FARM_BOUNDS.halfWidth, FARM_BOUNDS.halfWidth]) box(.009, .009, FARM_BOUNDS.halfDepth*2, wire, x, y, 0);
    for (const z of [-FARM_BOUNDS.halfDepth, FARM_BOUNDS.halfDepth]) box(FARM_BOUNDS.halfWidth*2, .009, .009, wire, 0, y, z);
  }

  // A distant shelter belt with irregular, non-conical crowns.
  const treeCrowns = [], treeTrunks = [];
  for (let i = 0; i < 47; i++) {
    const x = -110 + i * 4.8 + random() * 3, z = -67 - random() * 15, h = 5 + random() * 5;
    treeTrunks.push({ p: [x, h * .35, z], s: [.14 + random() * .1, h * .7, .17] });
    for (let j = 0; j < 11; j++) treeCrowns.push({ p: [x + (random() - .5) * 3, h * .6 + random() * h * .4, z + (random() - .5) * 3], s: [1.0 + random(), 1.3 + random() * 1.2, 1.1 + random()], c: ['#4b5335', '#666942', '#76744a', '#555f3c'][j % 4] });
  }
  instanced(new T.CylinderGeometry(.7, 1, 1, 7), surface('#68624f'), treeTrunks, false);
  instanced(new T.SphereGeometry(1, 9, 7), surface('#ffffff'), treeCrowns, false);

  // Powder-coated steel chassis, exposed struts, hydraulic lines and agricultural tires.
  const rover = new T.Group(); scene.add(rover);
  const paint = surface('#4f6356', .43, .48), dark = surface('#272e2d', .76, .15), steel = surface('#a9b1aa', .34, .83), rubber = surface('#282922', .95), dust = surface('#726b57', .94);
  rubber.bumpMap = fiberTexture; rubber.bumpScale = .006;
  rounded(2.35, .25, 2.8, .045, paint, 0, 1.925, 0, rover);
  for (const x of [-1, 1]) box(.11, .16, 2.9, dark, x, 1.76, 0, rover);
  rounded(1.35, .48, 1.65, .07, paint, 0, 2.28, -.1, rover);
  rounded(1.52, .065, 1.84, .025, steel, 0, 2.56, -.1, rover);
  box(1.4, .012, 1.7, surface('#35424b', .24, .4), 0, 2.6, -.1, rover);
  for (let x = -.63; x <= .64; x += .21) box(.009, .004, 1.65, steel, x, 2.61, -.1, rover);
  for (let z = -.83; z <= .7; z += .23) box(1.37, .004, .008, steel, 0, 2.611, z, rover);
  for (let i = 0; i < 9; i++) box(.72, .018, .025, dark, 0, 2.16 + i * .029, .744, rover);
  for (const x of [-1.04, 1.04]) for (const z of [-1.18, 1.18]) cylinder(.026, .026, .018, steel, x, 2.06, z, rover, 6);
  const wheels = [];
  for (const {id,x,z} of WHEEL_LAYOUT) {
    rounded(.17, 1.24, .22, .02, paint, x, 1.18, z, rover);
    segment([x, .72, z + .12], [x * .86, 1.83, z + .18], .033, steel, rover);
    const hose = new T.CatmullRomCurve3([new T.Vector3(x, .65, z - .15), new T.Vector3(x * .87, 1.1, z - .3), new T.Vector3(x * .9, 1.75, z - .22)]);
    add(new T.TubeGeometry(hose, 12, .016, 5, false), dark, 0, 0, 0, rover);
    const steering=new T.Group();steering.name='steering-'+id;steering.position.set(x,.55,z);rover.add(steering);
    const pivot=new T.Group();pivot.name='drive-'+id;steering.add(pivot);
    cylinder(.10,.10,.25,steel,x,.91,z,rover,16);
    const tire = cylinder(.50, .50, .31, rubber, 0, 0, 0, pivot, 40); tire.rotation.z = Math.PI / 2;
    for (const side of [-1, 1]) {
      const wall = add(new T.TorusGeometry(.405, .096, 8, 40), rubber, side * .135, 0, 0, pivot); wall.rotation.y = Math.PI / 2;
      const rim = cylinder(.245, .245, .025, steel, side * .18, 0, 0, pivot, 32); rim.rotation.z = Math.PI / 2;
      const hub = cylinder(.13, .13, .045, paint, side * .2, 0, 0, pivot, 20); hub.rotation.z = Math.PI / 2;
      for (let b = 0; b < 6; b++) { const a = b * Math.PI / 3, bolt = cylinder(.025, .025, .04, dark, side * .215, Math.sin(a) * .185, Math.cos(a) * .185, pivot, 6); bolt.rotation.z = Math.PI / 2; }
    }
    // Chevron lugs are merged per wheel instead of hundreds of draw calls.
    const lugGeometries = [];
    for (let i = 0; i < 20; i++) for (const side of [-1, 1]) {
      const a = i * Math.PI / 10, geo = new T.BoxGeometry(.2, .085, .07);
      const transform = new T.Object3D(); transform.rotation.x = -a; transform.rotateY(side * .42); transform.position.set(side * .075, Math.sin(a) * .52, Math.cos(a) * .52); transform.updateMatrix(); geo.applyMatrix4(transform.matrix); lugGeometries.push(geo);
    }
    const tread = mergeGeometries(lugGeometries); lugGeometries.forEach(g => g.dispose()); add(tread, rubber, 0, 0, 0, pivot);
    const dustBand = add(new T.TorusGeometry(.42, .009, 4, 40), dust, x > 0 ? .238 : -.238, 0, 0, pivot); dustBand.rotation.y = Math.PI / 2;
    wheels.push({ id, steering, pivot });
  }
  // Dual antenna phase centers and all optical mounts share the exported configuration.
  const whiteRadome=surface('#e5e5d9',.43,.05),orange=surface('#cc8139',.58,.25);
  for(const antenna of SENSOR_CONFIG.rtk){
    const [x,y,z]=antenna.position;
    segment([x,2.61,z],[x,y-.065,z],.026,steel,rover);
    cylinder(.13,.11,.045,orange,x,y-.065,z,rover,28);
    cylinder(.17,.15,.045,whiteRadome,x,y-.032,z,rover,32);
    const cap=add(new T.SphereGeometry(.17,28,12,0,Math.PI*2,0,Math.PI/2),whiteRadome,x,y-.011,z,rover);cap.scale.y=.36;cap.name=antenna.id;
  }
  const [ix,iy,iz]=SENSOR_CONFIG.imu.position;
  const imu=rounded(.18,.07,.13,.012,surface('#345e79',.4,.45),ix,iy,iz,rover);imu.name='imu-6axis';
  const [lx,ly,lz]=SENSOR_CONFIG.lidar.position;
  segment([lx,2.01,lz],[lx,ly-.10,lz],.034,steel,rover);
  cylinder(.17,.17,.21,dark,lx,ly,lz,rover,36).name='lidar-36-channel';
  cylinder(.176,.176,.105,surface('#34484a',.18,.35),lx,ly+.005,lz,rover,36);
  cylinder(.178,.178,.035,steel,lx,ly+.112,lz,rover,36);
  const glass=new T.MeshPhysicalMaterial({color:'#405d69',metalness:.25,roughness:.09,clearcoat:1});
  const cameraMounts={};
  for(const spec of SENSOR_CONFIG.cameras){
    const mount=new T.Group();mount.name='camera-'+spec.id;mount.position.set(...spec.position);mount.rotation.y=spec.yaw;rover.add(mount);
    rounded(.27,.18,.17,.026,dark,0,0,-.087,mount);
    const rim=cylinder(.066,.066,.035,steel,0,0,.003,mount,24);rim.rotation.x=Math.PI/2;
    const lens=cylinder(.047,.047,.024,glass,0,0,.023,mount,24);lens.rotation.x=Math.PI/2;
    cameraMounts[spec.id]=mount;
  }
  for(const x of [-.86,.86])rounded(.22,.09,.07,.02,surface('#d9dbcc',.22,.2),x,1.96,1.46,rover);
  const labelCanvas = document.createElement('canvas'); labelCanvas.width = 512; labelCanvas.height = 128;
  const ctx = labelCanvas.getContext('2d'); ctx.clearRect(0, 0, 512, 128); ctx.fillStyle = '#c9ceb9'; ctx.font = 'bold 62px "Noto Sans CJK SC", "Microsoft YaHei", sans-serif'; ctx.textAlign = 'center'; ctx.fillText('喵了个水蓝蓝', 256, 85);
  const label = new T.CanvasTexture(labelCanvas); label.colorSpace = T.SRGBColorSpace; textures.add(label);
  const labelMesh = add(new T.PlaneGeometry(.85, .2125), new T.MeshStandardMaterial({ map: label, transparent: true, roughness: .8, polygonOffset: true, polygonOffsetFactor: -1 }), 0, 2.29, -.932, rover); labelMesh.rotation.y = Math.PI;

  const hemi = new T.HemisphereLight('#d8e4ed', '#786951', .7); scene.add(hemi);
  const sun = new T.DirectionalLight('#fff1d8', 2.5); sun.position.set(-32, 41, 24); sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048); Object.assign(sun.shadow.camera, { left: -39, right: 39, top: 39, bottom: -39, near: 2, far: 120 });
  sun.shadow.normalBias = .018; sun.shadow.bias = -.00015; sun.shadow.radius = 2; scene.add(sun);
  scene.background = new T.Color('#c8d7df'); scene.fog = new T.FogExp2('#cbd5d6', .0035);

  const ready = new Promise(resolve => {
    new RGBELoader().load('/assets/farm/field-sky.hdr', texture => {
      if (disposed) { texture.dispose(); resolve(false); return; }
      texture.mapping = T.EquirectangularReflectionMapping; textures.add(texture);
      scene.background = texture; scene.environment = texture; scene.environmentIntensity = .5; scene.backgroundIntensity = .82;
      scene.backgroundRotation.y = .7; scene.environmentRotation.y = .7; resolve(true);
    }, undefined, () => resolve(false));
  });
  return {
    rover, wheels, cameraMounts, ready, setGrowthStage: crops.setStage,
    dispose: () => { disposed = true; for (const texture of textures) texture.dispose(); scene.environment = null; scene.background = null; },
  };
}
