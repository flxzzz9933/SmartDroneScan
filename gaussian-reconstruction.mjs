const vertexFields = [
  'x', 'y', 'z', 'scale_0', 'scale_1', 'scale_2', 'rot_0', 'rot_1', 'rot_2', 'rot_3',
  'f_dc_0', 'f_dc_1', 'f_dc_2', 'opacity',
];
const headerLimit = 64 * 1024;
const maxBytes = 256 * 1024 * 1024;
const maxGaussians = 1_000_000;
const sh0 = .28209479177387814;
const positiveScale = (value) => Math.exp(Math.max(-20, Math.min(6, value)));
const baseColor = (value) => Math.max(0, Math.min(1, .5 + sh0 * value));
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const plyTypes = {
  char: [1, 'getInt8'], int8: [1, 'getInt8'], uchar: [1, 'getUint8'], uint8: [1, 'getUint8'],
  short: [2, 'getInt16'], int16: [2, 'getInt16'], ushort: [2, 'getUint16'], uint16: [2, 'getUint16'],
  int: [4, 'getInt32'], int32: [4, 'getInt32'], uint: [4, 'getUint32'], uint32: [4, 'getUint32'],
  float: [4, 'getFloat32'], float32: [4, 'getFloat32'], double: [8, 'getFloat64'], float64: [8, 'getFloat64'],
};

export function parseGaussianPly(buffer, { upAxis = 'Y' } = {}) {
  if (upAxis !== 'Y' && upAxis !== 'Z') throw new Error('Choose Y-up or Z-up for the reconstruction.');
  if (buffer.byteLength > maxBytes) throw new Error('Choose a Gaussian PLY below 256 MiB.');
  const head = new TextDecoder('iso-8859-1').decode(new Uint8Array(buffer, 0, Math.min(buffer.byteLength, headerLimit)));
  const end = /^end_header\r?\n/m.exec(head);
  if (!end) throw new Error('Gaussian PLY header is incomplete.');
  const lines = head.slice(0, end.index).trimEnd().split(/\r?\n/);
  if (lines[0] !== 'ply' || lines[1] !== 'format binary_little_endian 1.0') {
    throw new Error('Use a binary little-endian Gaussian PLY export.');
  }
  const properties = new Map();
  let count = 0;
  let stride = 0;
  for (const line of lines.slice(2)) {
    const [keyword, type, name] = line.trim().split(/\s+/);
    if (keyword === 'element') {
      if (count) break;
      if (type !== 'vertex' || !/^\d+$/.test(name)) throw new Error('Gaussian PLY must start with a vertex element.');
      count = Number(name);
    }
    if (keyword === 'property') {
      const descriptor = Object.hasOwn(plyTypes, type) && plyTypes[type];
      if (!count || !descriptor || !name || properties.has(name)) throw new Error('Unsupported Gaussian PLY vertex layout.');
      properties.set(name, { offset: stride, getter: descriptor[1] });
      stride += descriptor[0];
    }
  }
  if (count < 1 || count > maxGaussians) throw new Error('Choose a PLY with 1 to 1,000,000 Gaussian splats.');
  if (!vertexFields.every((field) => properties.has(field))) {
    throw new Error('The PLY needs Gaussian scales, rotations, opacity and spherical-harmonic colors.');
  }
  const attributes = vertexFields.map((field) => properties.get(field));
  const start = end.index + end[0].length;
  if (start + count * stride > buffer.byteLength) throw new Error('Gaussian PLY vertex data is incomplete.');

  const input = new DataView(buffer);
  const values = new Float32Array(count * vertexFields.length);
  const min = [Infinity, Infinity, Infinity];
  const max = [-Infinity, -Infinity, -Infinity];
  const q90 = Math.SQRT1_2;
  for (let i = 0; i < count; i += 1) {
    const source = start + i * stride;
    const destination = i * vertexFields.length;
    for (let j = 0; j < attributes.length; j += 1) {
      const { offset, getter } = attributes[j];
      const value = input[getter](source + offset, true);
      if (!Number.isFinite(value) || Math.abs(value) > 1e8) throw new Error('The Gaussian PLY contains an invalid vertex.');
      values[destination + j] = value;
    }
    let [x, y, z, sx, sy, sz, w, qx, qy, qz, red, green, blue, opacity] = values.subarray(destination, destination + 14);
    if (upAxis === 'Z') {
      [y, z] = [z, -y];
      [w, qx, qy, qz] = [q90 * (w + qx), q90 * (qx - w), q90 * (qy + qz), q90 * (qz - qy)];
    }
    const length = Math.hypot(w, qx, qy, qz);
    if (!(length > 1e-10)) throw new Error('The Gaussian PLY contains a zero rotation quaternion.');
    const position = [x, y, z];
    for (let axis = 0; axis < 3; axis += 1) {
      min[axis] = Math.min(min[axis], position[axis]);
      max[axis] = Math.max(max[axis], position[axis]);
    }
    values.set([
      x, y, z, positiveScale(sx), positiveScale(sy), positiveScale(sz), qx / length, qy / length, qz / length, w / length,
      baseColor(red), baseColor(green), baseColor(blue), 1 / (1 + Math.exp(-opacity)),
    ], destination);
  }
  return { count, values, min, max, higherOrderColor: properties.has('f_rest_0') };
}

const vertexSource = `#version 300 es
precision highp float;
layout(location = 0) in vec3 center;
layout(location = 1) in vec3 scales;
layout(location = 2) in vec4 orientation;
layout(location = 3) in vec4 rgba;
uniform vec3 eye;
uniform vec3 right;
uniform vec3 up;
uniform vec3 forward;
uniform vec2 viewport;
uniform float focal;
uniform float near;
uniform float ceiling;
uniform bool liftExposure;
out vec2 gaussian;
out vec4 color;

vec3 rotateVector(vec3 axis) {
  return axis + 2.0 * cross(orientation.xyz, cross(orientation.xyz, axis) + orientation.w * axis);
}

vec3 cameraVector(vec3 vector) {
  return vec3(dot(right, vector), dot(up, vector), dot(forward, vector));
}

void main() {
  const vec2 corners[4] = vec2[4](vec2(-1.0,-1.0), vec2(1.0,-1.0), vec2(-1.0,1.0), vec2(1.0,1.0));
  gaussian = 3.0 * corners[gl_VertexID];
  color = rgba;
  // Match the other preview canvases without changing the background or stored SH coefficients.
  if (liftExposure) color.rgb = 0.99 * pow(max(color.rgb, vec3(0.0)), vec3(0.59)) + 0.015;
  vec3 p = cameraVector(center - eye);
  if (p.z <= near || rgba.a < 0.002 || center.y > ceiling) {
    gl_Position = vec4(2.0, 2.0, 2.0, 1.0);
    return;
  }
  float factor = focal / p.z;
  vec3 axisX = cameraVector(rotateVector(vec3(scales.x, 0.0, 0.0)));
  vec3 axisY = cameraVector(rotateVector(vec3(0.0, scales.y, 0.0)));
  vec3 axisZ = cameraVector(rotateVector(vec3(0.0, 0.0, scales.z)));
  vec3 depths = vec3(axisX.z, axisY.z, axisZ.z);
  vec3 dx = factor * (vec3(axisX.x, axisY.x, axisZ.x) - p.x / p.z * depths);
  vec3 dy = factor * (vec3(axisX.y, axisY.y, axisZ.y) - p.y / p.z * depths);

  // Project the three rotated Gaussian axes into screen covariance.
  float a = dot(dx, dx) + 0.20;
  float b = dot(dx, dy);
  float c = dot(dy, dy) + 0.20;
  float angle = 0.5 * atan(2.0 * b, a - c + 0.00001);
  vec2 major = vec2(cos(angle), sin(angle));
  vec2 minor = vec2(-major.y, major.x);
  float spread = length(vec2((a - c) * 0.5, b));
  float limit = length(viewport) * 2.0;
  float s1 = min(limit, sqrt(max(0.20, (a + c) * 0.5 + spread)));
  float s2 = min(limit, sqrt(max(0.20, (a + c) * 0.5 - spread)));
  vec2 offset = gaussian.x * s1 * major + gaussian.y * s2 * minor;
  gl_Position = vec4(2.0 * (factor * p.xy + offset) / viewport, 0.0, 1.0);
}`;

const fragmentSource = `#version 300 es
precision highp float;
in vec2 gaussian;
in vec4 color;
out vec4 pixel;
void main() {
  float radius = dot(gaussian, gaussian);
  if (radius > 9.0) discard;
  float alpha = min(0.99, color.a * exp(-0.5 * radius));
  pixel = vec4(color.rgb * alpha, alpha);
}`;

function shader(gl, kind, source) {
  const result = gl.createShader(kind);
  gl.shaderSource(result, source);
  gl.compileShader(result);
  if (!gl.getShaderParameter(result, gl.COMPILE_STATUS)) {
    const message = gl.getShaderInfoLog(result);
    gl.deleteShader(result);
    throw new Error(`Gaussian shader compilation failed: ${message}`);
  }
  return result;
}

function programFor(gl) {
  const vertex = shader(gl, gl.VERTEX_SHADER, vertexSource);
  let fragment;
  const program = gl.createProgram();
  try {
    fragment = shader(gl, gl.FRAGMENT_SHADER, fragmentSource);
    gl.attachShader(program, vertex);
    gl.attachShader(program, fragment);
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
    return program;
  } catch (error) {
    gl.deleteProgram(program);
    throw error;
  } finally {
    gl.deleteShader(vertex);
    if (fragment) gl.deleteShader(fragment);
  }
}

export class GaussianReconstructionView {
  constructor(canvas) {
    this.canvas = canvas;
    this.revision = 0;
  }

  initialize() {
    if (this.gl) return;
    if (this.disposed) throw new Error('This reconstruction viewer has closed.');
    const gl = this.canvas.getContext('webgl2', { alpha: false, antialias: false });
    if (!gl) throw new Error('The Gaussian reconstruction viewer requires WebGL 2.');
    const program = programFor(gl);
    this.gl = gl;
    this.program = program;
    this.buffer = gl.createBuffer();
    this.vertices = gl.createVertexArray();
    this.uniforms = Object.fromEntries(['eye', 'right', 'up', 'forward', 'viewport', 'focal', 'near', 'ceiling', 'liftExposure']
      .map((name) => [name, gl.getUniformLocation(this.program, name)]));
    gl.bindVertexArray(this.vertices);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    [[3, 0], [3, 3], [4, 6], [4, 10]].forEach(([width, offset], attribute) => {
      gl.enableVertexAttribArray(attribute);
      gl.vertexAttribPointer(attribute, width, gl.FLOAT, false, vertexFields.length * 4, offset * 4);
      gl.vertexAttribDivisor(attribute, 1);
    });
    gl.disable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
  }

  async load(fileOrUrl, options) {
    this.abort?.abort();
    const revision = ++this.revision;
    const abort = new AbortController();
    this.abort = abort;
    try {
      const remote = typeof fileOrUrl === 'string' || fileOrUrl instanceof URL;
      let source = fileOrUrl;
      if (remote) {
        source = await fetch(fileOrUrl, { signal: abort.signal });
        if (!source.ok) throw new Error(`The reconstruction file is unavailable (HTTP ${source.status}).`);
      }
      if ((remote ? Number(source.headers.get('Content-Length')) : source.size) > maxBytes) {
        throw new Error('Choose a Gaussian PLY below 256 MiB.');
      }
      const bytes = await source.arrayBuffer();
      if (revision !== this.revision) throw new DOMException('A newer reconstruction replaced this request.', 'AbortError');
      const next = parseGaussianPly(bytes, options);
      this.initialize();
      if (this.gl.isContextLost()) throw new Error('The reconstruction viewer lost its WebGL context. Reload the workbench.');
      this.model = next;
      this.sorted = new Float32Array(next.values.length);
      this.indices = Uint32Array.from({ length: next.count }, (_, index) => index);
      this.depth = new Float32Array(next.count);
      this.lastFrame = null;
      this.lastSort = null;
      const { count, higherOrderColor } = next;
      return { count, higherOrderColor };
    } finally {
      if (this.abort === abort) this.abort = null;
    }
  }

  draw(view = {}) {
    if (!this.model || this.gl.isContextLost()) return false;
    const rect = this.canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return false;
    const resolution = Math.min(globalThis.devicePixelRatio || 1, 1600 / Math.max(rect.width, rect.height));
    const width = Math.max(1, Math.round(rect.width * resolution));
    const height = Math.max(1, Math.round(rect.height * resolution));
    const { angle = .8, zoom = 1, panX = 0, panY = 0, cutaway = false } = view;
    const pitch = Math.max(-1.49, Math.min(1.49, view.pitch ?? .29));
    const focus = view.focus;
    const signature = [width, height, angle, pitch, zoom, panX, panY, cutaway, view.enclosed, view.exposure,
      focus?.x, focus?.y, focus?.z].join(':');
    if (signature === this.lastFrame) return true;
    this.lastFrame = signature;

    const { gl, model, canvas, uniforms } = this;
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const sin = Math.sin(angle), cos = Math.cos(angle), sinPitch = Math.sin(pitch), cosPitch = Math.cos(pitch);
    const right = [cos, 0, -sin];
    const up = [-sin * sinPitch, cosPitch, -cos * sinPitch];
    const forward = [-sin * cosPitch, -sinPitch, -cos * cosPitch];
    const focal = height * 1.20;
    const [maxX, maxY, maxZ] = model.max;
    const [minX, minY, minZ] = model.min;
    const ceiling = cutaway ? minY + (view.enclosed ? .50 : .78) * (maxY - minY) : maxY;
    const boundsCenter = [(minX + maxX) / 2, (minY + ceiling) / 2, (minZ + maxZ) / 2];
    const center = focus ? [focus.x, focus.y, focus.z] : boundsCenter;
    const radius = Math.max(.35, Math.hypot(...model.min.map((value, i) => model.max[i] - value)) / 2);
    let fit = radius * .5;
    for (const x of [minX, maxX]) {
      for (const y of [minY, ceiling]) {
        for (const z of [minZ, maxZ]) {
          const corner = [x - center[0], y - center[1], z - center[2]];
          const room = Math.max(Math.abs(dot(corner, right)) / width, Math.abs(dot(corner, up)) / height);
          fit = Math.max(fit, focal * room / .40 - dot(corner, forward));
        }
      }
    }
    const distance = fit / zoom;
    const eye = center.map((value, i) => value - forward[i] * distance + (panX * right[i] + panY * up[i]) * radius);

    gl.viewport(0, 0, width, height);
    gl.clearColor(.035, .06, .095, 1);
    gl.clear(gl.COLOR_BUFFER_BIT);
    gl.useProgram(this.program);
    gl.bindVertexArray(this.vertices);
    const direction = [angle, pitch].join(':');
    if (this.lastSort !== direction) {
      this.sort(forward);
      this.lastSort = direction;
    }
    for (const [name, vector] of Object.entries({ eye, right, up, forward })) gl.uniform3fv(uniforms[name], vector);
    gl.uniform2f(uniforms.viewport, width, height);
    gl.uniform1f(uniforms.focal, focal);
    gl.uniform1f(uniforms.near, Math.max(1e-5, radius * .0004));
    gl.uniform1f(uniforms.ceiling, cutaway ? ceiling : 1e9);
    gl.uniform1i(uniforms.liftExposure, view.exposure ? 1 : 0);
    gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, model.count);
    return true;
  }

  sort(forward) {
    const { depth, indices, model, sorted, gl } = this;
    const { values, count } = model;
    const stride = vertexFields.length;
    for (let i = 0; i < count; i += 1) {
      const offset = i * stride;
      depth[i] = values[offset] * forward[0] + values[offset + 1] * forward[1] + values[offset + 2] * forward[2];
    }
    indices.sort((a, b) => depth[b] - depth[a]);
    for (let destination = 0; destination < count; destination += 1) {
      const source = indices[destination] * stride;
      for (let j = 0; j < stride; j += 1) sorted[destination * stride + j] = values[source + j];
    }
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    gl.bufferData(gl.ARRAY_BUFFER, sorted, gl.DYNAMIC_DRAW);
  }

  clear() {
    this.revision += 1;
    this.abort?.abort();
    this.model = this.sorted = this.indices = this.depth = null;
    if (this.gl && !this.gl.isContextLost()) {
      const { gl } = this;
      gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
      gl.bufferData(gl.ARRAY_BUFFER, 0, gl.DYNAMIC_DRAW);
      gl.clearColor(.035, .06, .095, 1);
      gl.clear(gl.COLOR_BUFFER_BIT);
    }
  }

  dispose() {
    this.clear();
    if (this.gl) {
      this.gl.deleteVertexArray(this.vertices);
      this.gl.deleteBuffer(this.buffer);
      this.gl.deleteProgram(this.program);
      this.gl = null;
    }
    this.disposed = true;
  }
}
