import * as THREE from 'three';
import { GLTFLoader } from './vendor/GLTFLoader.js';
import { canvasSurface } from './view-renderers.mjs';
import { BODY_RADIUS, CAMERA_HEIGHT, CAMERA_WIDTH, HORIZONTAL_FOV, cameraBasis } from './spatial-flight.mjs';

const MAX_MODEL_BYTES = 160 * 1024 * 1024;
const COMPRESSED_EXTENSIONS = ['KHR_draco_mesh_compression', 'EXT_meshopt_compression', 'KHR_texture_basisu'];

export function validateLocalGlb(bytes) {
  if (!(bytes instanceof ArrayBuffer) || bytes.byteLength < 20) throw new Error('Choose a glTF 2.0 GLB file.');
  const header = new DataView(bytes);
  if (header.getUint32(0, true) !== 0x46546c67 || header.getUint32(4, true) !== 2 ||
    header.getUint32(8, true) !== bytes.byteLength || header.getUint32(16, true) !== 0x4e4f534a) {
    throw new Error('The file does not have a valid glTF 2.0 GLB header.');
  }
  const length = header.getUint32(12, true);
  if (length < 2 || length % 4 !== 0 || length > bytes.byteLength - 20) throw new Error('The GLB JSON chunk is incomplete.');
  const manifest = JSON.parse(new TextDecoder().decode(new Uint8Array(bytes, 20, length)));
  if (manifest.asset?.version !== '2.0') throw new Error('The model must use glTF 2.0.');
  const external = [...(manifest.buffers ?? []), ...(manifest.images ?? [])].find((asset) => (
    asset.uri !== undefined && (typeof asset.uri !== 'string' || !asset.uri.startsWith('data:'))
  ));
  if (external) throw new Error('Export a self-contained GLB with all geometry and textures embedded.');
  const extensions = new Set([...(manifest.extensionsUsed ?? []), ...(manifest.extensionsRequired ?? [])]);
  const unsupported = COMPRESSED_EXTENSIONS.find((name) => extensions.has(name));
  if (unsupported) throw new Error(`${unsupported} requires a decoder. Export a GLB with Draco, meshopt, and Basis/KTX2 compression disabled.`);
}

export async function loadSceneModel(file, upAxis) {
  if (file.size > MAX_MODEL_BYTES) throw new Error('Choose a GLB below 160 MiB.');
  if (upAxis !== 'Y' && upAxis !== 'Z') throw new Error('Choose Y-up or Z-up.');
  const bytes = await file.arrayBuffer();
  validateLocalGlb(bytes);
  const fingerprint = globalThis.crypto?.subtle
    ? Array.from(new Uint8Array(await crypto.subtle.digest('SHA-256', bytes)), (value) => value.toString(16).padStart(2, '0')).join('')
    : null;
  // GLTFLoader creates blob URLs for embedded images and data URLs for embedded URI assets.
  const manager = new THREE.LoadingManager().setURLModifier((url) => {
    if (url.startsWith('blob:') || url.startsWith('data:')) return url;
    throw new Error('Scene files must not reference external assets.');
  });
  const gltf = await new GLTFLoader(manager).parseAsync(bytes, '');
  const root = new THREE.Group();
  root.add(gltf.scene);
  if (upAxis === 'Z') root.rotation.x = -Math.PI / 2;
  root.updateMatrixWorld(true);
  const bounds = new THREE.Box3().setFromObject(root);
  if (bounds.isEmpty() || ![...bounds.min.toArray(), ...bounds.max.toArray()].every(Number.isFinite)) {
    disposeSceneModel(root);
    throw new Error('The GLB must contain finite, spatial scene geometry.');
  }
  return { root, bounds, fingerprint: fingerprint ? `${upAxis}-${fingerprint}` : null };
}

export function buildSyntheticModel(vertices, bounds) {
  const position = new THREE.Float32BufferAttribute(vertices, 3);
  const colors = new Float32Array(vertices.length);
  const palette = ['#699494', '#ae8f6f', '#7893ad', '#877a97', '#95a379'];
  const color = new THREE.Color();
  for (let index = 0; index < position.count; index += 1) {
    const item = Math.floor(index / 36);
    color.set(item === 0 ? '#354c56' : item < 5 ? '#789aaa' : palette[item % palette.length]);
    color.toArray(colors, index * 3);
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', position);
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
  geometry.computeVertexNormals();
  const root = new THREE.Group();
  root.add(new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ vertexColors: true, roughness: .92 })));
  const { min, max } = bounds;
  const size = Math.max(max.x - min.x, max.z - min.z);
  const grid = new THREE.GridHelper(size, Math.round(size), '#617987', '#405761');
  grid.position.set((max.x + min.x) / 2, .003, (max.z + min.z) / 2);
  root.add(grid);
  return { root, bounds: new THREE.Box3(new THREE.Vector3(min.x, min.y, min.z), new THREE.Vector3(max.x, max.y, max.z)) };
}

export function collectSceneTriangles(root, maxTriangles, { gridOnly = false } = {}) {
  const meshes = [];
  let count = 0;
  root.traverseVisible((object) => {
    const position = object.geometry?.attributes?.position;
    if (!object.isMesh || !position || object.count === 0) return;
    const index = object.geometry.index;
    const itemCount = index?.count ?? position.count;
    const start = Math.min(itemCount, object.geometry.drawRange.start);
    const end = Math.min(itemCount, start + object.geometry.drawRange.count);
    const triangles = Math.floor((end - start) / 3);
    if (!triangles) return;
    const instances = object.isInstancedMesh ? object.count : 1;
    count += triangles * instances;
    meshes.push({ object, index, start, end: start + triangles * 3, instances });
  });
  if (count === 0) throw new Error('The GLB contains no visible triangle meshes.');
  if (count > maxTriangles) {
    const limit = maxTriangles.toLocaleString('en');
    if (gridOnly) {
      throw new RangeError(`Automatic grid generation supports up to ${limit} triangles. Simplify the mesh or load a navigation grid JSON.`);
    }
    throw new RangeError(`3D flight supports up to ${limit} triangles. Simplify the mesh and re-export the GLB.`);
  }
  const result = new Float32Array(count * 9);
  const point = new THREE.Vector3();
  const world = new THREE.Matrix4();
  const instance = new THREE.Matrix4();
  let cursor = 0;
  for (const { object, index, start, end, instances } of meshes) {
    for (let i = 0; i < instances; i += 1) {
      world.copy(object.matrixWorld);
      if (object.isInstancedMesh) {
        object.getMatrixAt(i, instance);
        world.multiply(instance);
      }
      for (let j = start; j < end; j += 1) {
        object.getVertexPosition(index ? index.getX(j) : j, point).applyMatrix4(world);
        if (!Number.isFinite(point.x) || !Number.isFinite(point.y) || !Number.isFinite(point.z)) {
          throw new Error('The GLB contains a non-finite mesh position.');
        }
        point.toArray(result, cursor);
        cursor += 3;
      }
    }
  }
  return result;
}

function sceneMaterials(root) {
  const materials = new Set();
  root.traverse((object) => {
    if (Array.isArray(object.material)) for (const material of object.material) materials.add(material);
    else if (object.material) materials.add(object.material);
  });
  return materials;
}

export function disposeSceneModel(root) {
  const geometries = new Set();
  root.traverse((object) => { if (object.geometry) geometries.add(object.geometry); });
  const textures = new Set();
  for (const material of sceneMaterials(root)) {
    for (const value of Object.values(material)) if (value?.isTexture) textures.add(value);
    material.dispose();
  }
  const bitmaps = new Set();
  for (const texture of textures) {
    if (typeof texture.image?.close === 'function') bitmaps.add(texture.image);
    texture.dispose();
  }
  for (const bitmap of bitmaps) bitmap.close();
  for (const geometry of geometries) geometry.dispose();
}

function observedMask(root, navigation) {
  const { scene: { width, height }, transform } = navigation;
  const texture = new THREE.DataTexture(new Uint8Array(width * height), width, height, THREE.RedFormat);
  const enabled = { value: false };
  const bounds = { value: new THREE.Vector4(transform.originX, transform.originZ, width * transform.cellSize, height * transform.cellSize) };
  for (const material of sceneMaterials(root)) {
    material.side = THREE.DoubleSide;
    material.onBeforeCompile = (shader) => {
      shader.uniforms.navUseMask = enabled;
      shader.uniforms.navMask = { value: texture };
      shader.uniforms.navBounds = bounds;
      shader.vertexShader = shader.vertexShader.replace('#include <common>', `#include <common>
        varying vec2 navWorldXZ;`).replace('#include <project_vertex>', `
        vec4 navLocal = vec4(transformed, 1.0);
        #ifdef USE_INSTANCING
          navLocal = instanceMatrix * navLocal;
        #endif
        navWorldXZ = (modelMatrix * navLocal).xz;
        #include <project_vertex>`);
      shader.fragmentShader = shader.fragmentShader.replace('#include <common>', `#include <common>
        varying vec2 navWorldXZ;
        uniform bool navUseMask;
        uniform sampler2D navMask;
        uniform vec4 navBounds;`).replace('#include <clipping_planes_fragment>', `#include <clipping_planes_fragment>
        if (navUseMask) {
          vec2 uv = (navWorldXZ - navBounds.xy) / navBounds.zw;
          if (any(lessThan(uv, vec2(0.0))) || any(greaterThanEqual(uv, vec2(1.0))) || texture2D(navMask, uv).r < 0.5) discard;
        }`);
    };
    material.customProgramCacheKey = () => 'smartdronescan-observed-footprint';
  }
  return { texture, enabled };
}

export class MeshSceneViews {
  constructor(model, navigation) {
    this.model = model;
    this.navigation = navigation;
    const renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer = renderer;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#12222d');
    this.scene.add(model.root, new THREE.HemisphereLight(0xf0f8ff, 0xa2a6a1, 1.9));
    const sunlight = new THREE.DirectionalLight(0xffffff, 1.55);
    sunlight.position.set(2, 8, 4);
    this.scene.add(sunlight);
    const { cellSize, flightY, floorY } = navigation.transform;
    this.radius = Math.max(model.bounds.getSize(new THREE.Vector3()).length() / 2, cellSize * 2);
    const near = Math.max(.003, Math.min(.02, cellSize * .03));
    const far = Math.max(100, this.radius * 30);
    this.fpv = new THREE.PerspectiveCamera(45, 1, near, far);
    this.orbit = new THREE.PerspectiveCamera(42, 1, near, far);
    this.cutaway = [new THREE.Plane(new THREE.Vector3(0, -1, 0), Math.max(floorY + 1.55, flightY + .33))];
    this.mask = observedMask(model.root, navigation);
    this.geometryMaterials = sceneMaterials(model.root);
    this.blocked = new Set(navigation.scene.obstacles.map(({ x, y }) => y * navigation.scene.width + x));

    this.trip = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#70e2c2', depthTest: false }));
    this.planned = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#ffd086', transparent: true, opacity: .8, depthTest: false }));
    this.route = new THREE.Group();
    this.drone = new THREE.Mesh(new THREE.SphereGeometry(cellSize * .21, 12, 10), new THREE.MeshBasicMaterial({ color: '#70e2c2', depthTest: false }));
    this.target = new THREE.Mesh(new THREE.SphereGeometry(cellSize * .14, 12, 10), new THREE.MeshBasicMaterial({ color: '#ffd086' }));
    this.route.add(this.trip, this.planned, this.drone);
    this.scene.add(this.route, this.target);

    this.spatial = new THREE.Group();
    this.cloud = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: '#82e5d2', size: .028 }));
    this.rgbdSurface = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({
      side: THREE.DoubleSide, vertexColors: true,
    }));
    this.spatialTrip = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#70e2c2', depthTest: false }));
    this.spatialPlan = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#ffd086', depthTest: false }));
    this.spatialDrone = new THREE.Mesh(new THREE.SphereGeometry(BODY_RADIUS, 10, 8), new THREE.MeshBasicMaterial({ color: '#b0ffed', depthTest: false }));
    this.cameraDirection = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), .38, 0x9ecaff, .09, .045);
    this.bodyDirection = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), .28, 0x70e2c2, .07, .038);
    this.spatial.add(this.cloud, this.rgbdSurface, this.spatialTrip, this.spatialPlan, this.spatialDrone, this.bodyDirection, this.cameraDirection);
    this.spatial.visible = false;
    this.scene.add(this.spatial);
  }

  world({ x, y }, centered = false) {
    const { originX, originZ, cellSize, flightY } = this.navigation.transform;
    const shift = centered ? .5 : 0;
    return new THREE.Vector3(originX + (x + shift) * cellSize, flightY, originZ + (y + shift) * cellSize);
  }

  updateFrame(run, frame, routeColor) {
    if (this.previousRun === run && this.previousFrame === frame) return;
    this.previousRun = run;
    this.previousFrame = frame;
    const { width, height } = this.navigation.scene;
    const mask = this.mask.texture.image.data;
    mask.fill(0);
    for (const { x, y } of frame.observed) {
      mask[y * width + x] = 255;
      for (const [neighborX, neighborY] of [[x - 1, y], [x + 1, y], [x, y - 1], [x, y + 1]]) {
        const cell = neighborY * width + neighborX;
        if (neighborX >= 0 && neighborX < width && neighborY >= 0 && neighborY < height && this.blocked.has(cell)) mask[cell] = 255;
      }
    }
    this.mask.texture.needsUpdate = true;
    for (const [line, positions] of [
      [this.trip, run.frames.slice(0, frame.step + 1).map(({ position }) => position)], [this.planned, frame.path],
    ]) {
      line.geometry.dispose();
      line.geometry = new THREE.BufferGeometry().setFromPoints(positions.map((position) => this.world(position, true)));
    }
    this.trip.material.color.set(routeColor);
    this.drone.material.color.set(routeColor);
    if (frame.waypoint) this.target.position.copy(this.world(frame.waypoint, true));
  }

  paint(canvas, camera, positionCamera) {
    const surface = canvasSurface(canvas);
    if (!surface) return;
    const { context, width, height } = surface;
    const scale = Math.min(1.5, 1250 / Math.max(width, height));
    const renderWidth = Math.max(1, Math.round(width * scale));
    const renderHeight = Math.max(1, Math.round(height * scale));
    if (this.renderer.domElement.width !== renderWidth || this.renderer.domElement.height !== renderHeight) {
      this.renderer.setSize(renderWidth, renderHeight, false);
    }
    camera.aspect = width / height;
    positionCamera();
    camera.updateProjectionMatrix();
    this.renderer.render(this.scene, camera);
    context.drawImage(this.renderer.domElement, 0, 0, width, height);
  }

  positionOrbit(view, eye, cutaway, bounds = this.model.bounds) {
    const focused = view.follow || view.center;
    const { min, max } = bounds;
    const top = cutaway ? Math.min(max.y, Math.max(min.y, this.cutaway[0].constant)) : max.y;
    const center = view.follow ? eye : view.center ? this.world(view.center) : bounds.getCenter(new THREE.Vector3());
    if (!focused) center.y = (min.y + top) / 2;
    const outward = new THREE.Vector3(Math.sin(view.angle), .72, Math.cos(view.angle)).normalize();
    let distance = Math.max(this.navigation.transform.cellSize * 5, this.radius * .60);
    if (!focused) {
      const right = new THREE.Vector3().crossVectors(this.orbit.up, outward).normalize();
      const up = new THREE.Vector3().crossVectors(outward, right);
      const corner = new THREE.Vector3();
      const tanVertical = Math.tan(this.orbit.fov * Math.PI / 360) * .86;
      const tanHorizontal = tanVertical * this.orbit.aspect;
      distance = 0;
      for (const x of [min.x, max.x]) {
        for (const y of [min.y, top]) {
          for (const z of [min.z, max.z]) {
            corner.set(x, y, z).sub(center);
            const depth = corner.dot(outward);
            const room = Math.max(Math.abs(corner.dot(right)) / tanHorizontal, Math.abs(corner.dot(up)) / tanVertical);
            distance = Math.max(distance, depth + room);
          }
        }
      }
    }
    this.orbit.position.copy(center).addScaledVector(outward, distance / view.zoom);
    this.orbit.lookAt(center);
  }

  draw(run, frame, pose, canvases, observedView, overviewView, palette, showTarget, cutaway) {
    this.updateFrame(run, frame, palette.route);
    this.renderer.localClippingEnabled = false;
    this.model.root.visible = true;
    this.spatial.visible = false;
    const eye = this.world(pose);
    this.drone.position.copy(eye);
    this.route.visible = false;
    this.target.visible = showTarget && Boolean(frame.waypoint);
    this.mask.enabled.value = false;
    this.renderer.clippingPlanes = [];
    this.paint(canvases.camera, this.fpv, () => {
      this.fpv.fov = 2 * Math.atan(Math.tan(HORIZONTAL_FOV / 2) / this.fpv.aspect) * 180 / Math.PI;
      this.fpv.position.copy(eye);
      this.fpv.lookAt(eye.x + Math.cos(pose.angle), eye.y, eye.z + Math.sin(pose.angle));
    });

    this.route.visible = true;
    this.target.visible = Boolean(frame.waypoint);
    for (const [canvas, view, observedOnly] of [[canvases.observed, observedView, true], [canvases.overview, overviewView, false]]) {
      this.mask.enabled.value = observedOnly;
      this.planned.visible = !observedOnly;
      const useCutaway = cutaway || observedOnly;
      this.renderer.clippingPlanes = useCutaway ? this.cutaway : [];
      this.paint(canvas, this.orbit, () => this.positionOrbit(view, eye, useCutaway));
    }
  }

  setSpatialCamera(pose) {
    const { position, forward } = cameraBasis(pose);
    this.fpv.fov = 2 * Math.atan(Math.tan(HORIZONTAL_FOV / 2) / this.fpv.aspect) * 180 / Math.PI;
    this.fpv.position.set(position.x, position.y, position.z);
    this.fpv.lookAt(position.x + forward.x, position.y + forward.y, position.z + forward.z);
  }

  spatialCameraOnly() {
    this.model.root.visible = true;
    this.spatial.visible = this.route.visible = this.target.visible = false;
    this.mask.enabled.value = false;
    this.renderer.clippingPlanes = [];
    this.renderer.localClippingEnabled = false;
  }

  captureSpatial(pose, { pixels = false, encode = true } = {}) {
    this.spatialCameraOnly();
    this.renderer.setSize(CAMERA_WIDTH, CAMERA_HEIGHT, false);
    this.fpv.aspect = CAMERA_WIDTH / CAMERA_HEIGHT;
    this.setSpatialCamera(pose);
    this.fpv.updateProjectionMatrix();
    this.renderer.render(this.scene, this.fpv);
    const frame = {};
    if (encode) frame.rgbDataUrl = this.renderer.domElement.toDataURL('image/png');
    if (pixels) {
      if (!this.sensor2D) {
        const canvas = document.createElement('canvas');
        canvas.width = CAMERA_WIDTH;
        canvas.height = CAMERA_HEIGHT;
        this.sensor2D = canvas.getContext('2d', { willReadFrequently: true });
      }
      this.sensor2D.drawImage(this.renderer.domElement, 0, 0);
      frame.pixels = this.sensor2D.getImageData(0, 0, CAMERA_WIDTH, CAMERA_HEIGHT);
    }
    return frame;
  }

  drawSpatial(pose, history, points, target, canvases, observedView, overviewView, cutaway, rgbd, observations) {
    this.spatialCameraOnly();
    this.paint(canvases.camera, this.fpv, () => this.setSpatialCamera(pose));
    const asVector = ({ x, y, z }) => new THREE.Vector3(x, y, z);
    const update = (object, positions) => {
      object.geometry.dispose();
      object.geometry = new THREE.BufferGeometry().setFromPoints(positions.map(asVector));
    };
    if (this.spatialPoints !== points) {
      this.spatialPoints = points;
      update(this.cloud, points);
    }
    if (this.surfaceFrame !== rgbd) {
      this.surfaceFrame = rgbd;
      this.rgbdSurface.geometry.dispose();
      this.rgbdSurface.geometry = new THREE.BufferGeometry()
        .setAttribute('position', new THREE.BufferAttribute(rgbd.positions, 3))
        .setAttribute('color', new THREE.BufferAttribute(rgbd.colors, 3));
      this.rgbdSurface.geometry.computeBoundingBox();
    }
    update(this.spatialTrip, [...history, pose.position]);
    update(this.spatialPlan, target ? [pose.position, target] : []);
    const eye = asVector(pose.position);
    this.spatialDrone.position.copy(eye);
    this.bodyDirection.position.copy(eye);
    this.bodyDirection.setDirection(new THREE.Vector3(Math.cos(pose.bodyYaw), 0, Math.sin(pose.bodyYaw)));
    this.cameraDirection.position.copy(eye);
    this.cameraDirection.setDirection(asVector(cameraBasis(pose).forward));
    this.spatial.visible = true;
    for (const [canvas, view, observedOnly] of [[canvases.observed, observedView, true], [canvases.overview, overviewView, false]]) {
      this.model.root.visible = !observedOnly;
      this.cloud.visible = observedOnly && observations;
      this.rgbdSurface.visible = observedOnly && !observations;
      this.spatialPlan.visible = !observedOnly && Boolean(target);
      this.spatialTrip.visible = this.spatialDrone.visible = this.cameraDirection.visible = this.bodyDirection.visible = !observedOnly || observations;
      this.renderer.localClippingEnabled = cutaway && !observedOnly;
      if (this.renderer.localClippingEnabled) {
        for (const material of this.geometryMaterials) material.clippingPlanes = this.cutaway;
      }
      const framing = observedOnly && !observations && rgbd.faces ? this.rgbdSurface.geometry.boundingBox : undefined;
      this.paint(canvas, this.orbit, () => this.positionOrbit(view, eye, cutaway && !observedOnly, framing));
    }
    this.model.root.visible = true;
  }

  dispose() {
    this.mask.texture.dispose();
    disposeSceneModel(this.scene);
    this.renderer.dispose();
    this.renderer.forceContextLoss();
  }
}
