import { cameraBasis } from './spatial-flight.mjs';

const axes = ['x', 'y', 'z'];
const linearColor = (byte) => {
  const value = byte / 255;
  return value <= .04045 ? value / 12.92 : ((value + .055) / 1.055) ** 2.4;
};

// Use optical-z depth and the same pinhole camera as the rendered RGB image.
export function rgbdSurface(pose, depth, image) {
  const { position, forward, right, up } = cameraBasis(pose);
  const points = new Array(depth.values.length);
  const positions = [];
  const colors = [];
  for (let y = 0; y < depth.height; y += 1) {
    for (let x = 0; x < depth.width; x += 1) {
      const index = y * depth.width + x;
      const distance = depth.values[index];
      if (!(distance > 0)) continue;
      const u = (x - depth.cx) / depth.fx;
      const v = (depth.cy - y) / depth.fy;
      const point = axes.map((axis) => position[axis] + distance * (forward[axis] + u * right[axis] + v * up[axis]));
      const rx = Math.floor((x + .5) * image.width / depth.width);
      const ry = Math.floor((y + .5) * image.height / depth.height);
      const pixel = 4 * (ry * image.width + rx);
      points[index] = { point, distance, color: [0, 1, 2].map((channel) => linearColor(image.data[pixel + channel])) };
    }
  }
  const add = (a, b, c) => {
    if (!a || !b || !c) return;
    const nearest = Math.min(a.distance, b.distance, c.distance);
    const farthest = Math.max(a.distance, b.distance, c.distance);
    if (farthest - nearest > Math.max(.13, nearest * .11)) return;
    for (const { point, color } of [a, b, c]) {
      positions.push(...point);
      colors.push(...color);
    }
  };
  for (let y = 0; y < depth.height - 1; y += 1) {
    for (let x = 0; x < depth.width - 1; x += 1) {
      const i = y * depth.width + x;
      add(points[i], points[i + 1], points[i + depth.width]);
      add(points[i + 1], points[i + depth.width + 1], points[i + depth.width]);
    }
  }
  return { positions: new Float32Array(positions), colors: new Float32Array(colors) };
}

export function combineRgbdSurfaces(frames, maxFaces = 45000) {
  const positions = [];
  const colors = [];
  const occupied = new Set();
  for (const frame of frames) {
    for (let vertex = 0; vertex < frame.positions.length && occupied.size < maxFaces; vertex += 9) {
      const key = [0, 1, 2].map((axis) => Math.floor(
        (frame.positions[vertex + axis] + frame.positions[vertex + 3 + axis] + frame.positions[vertex + 6 + axis]) / .15,
      )).join('/');
      if (occupied.has(key)) continue;
      occupied.add(key);
      for (let channel = 0; channel < 9; channel += 1) {
        positions.push(frame.positions[vertex + channel]);
        colors.push(frame.colors[vertex + channel]);
      }
    }
    if (occupied.size >= maxFaces) break;
  }
  return { positions: new Float32Array(positions), colors: new Float32Array(colors), faces: occupied.size };
}
