const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const subtract = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const addScaled = (a, b, scale) => [a[0] + b[0] * scale, a[1] + b[1] * scale, a[2] + b[2] * scale];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const normSquared = (a) => dot(a, a);
const clamp = (value, low, high) => Math.max(low, Math.min(value, high));
const EPSILON = 1e-12;

function intersection(origin, direction, a, b, c) {
  const edge1 = subtract(b, a);
  const edge2 = subtract(c, a);
  const p = cross(direction, edge2);
  const det = dot(edge1, p);
  if (Math.abs(det) < EPSILON) return Infinity;
  const s = subtract(origin, a);
  const u = dot(s, p) / det;
  if (u < 0 || u > 1) return Infinity;
  const q = cross(s, edge1);
  const v = dot(direction, q) / det;
  if (v < 0 || u + v > 1) return Infinity;
  const t = dot(edge2, q) / det;
  return t >= 0 ? t : Infinity;
}

function pointSegment(point, start, end) {
  const direction = subtract(end, start);
  const delta = subtract(point, start);
  const length = normSquared(direction);
  const t = length ? clamp(dot(delta, direction) / length, 0, 1) : 0;
  return normSquared(addScaled(delta, direction, -t));
}

function segmentDistance(a, b, c, d) {
  const u = subtract(b, a);
  const v = subtract(d, c);
  const delta = subtract(a, c);
  const uu = dot(u, u);
  const vv = dot(v, v);
  const uv = dot(u, v);
  const du = dot(delta, u);
  const dv = dot(delta, v);
  const denominator = uu * vv - uv * uv;
  if (denominator > EPSILON * uu * vv) {
    const s = (uv * dv - vv * du) / denominator;
    const t = (uu * dv - uv * du) / denominator;
    if (s >= 0 && s <= 1 && t >= 0 && t <= 1) return normSquared(addScaled(addScaled(delta, u, s), v, -t));
  }
  return Math.min(pointSegment(a, c, d), pointSegment(b, c, d), pointSegment(c, a, b), pointSegment(d, a, b));
}

function faceDistance(point, a, b, c) {
  const ab = subtract(b, a);
  const ac = subtract(c, a);
  const normal = cross(ab, ac);
  const length = normSquared(normal);
  if (length === 0) return Infinity;
  if (dot(cross(ab, subtract(point, a)), normal) < 0 ||
      dot(cross(subtract(c, b), subtract(point, b)), normal) < 0 ||
      dot(cross(subtract(a, c), subtract(point, c)), normal) < 0) return Infinity;
  return dot(subtract(point, a), normal) ** 2 / length;
}

function capsuleHits(start, end, radiusSquared, a, b, c) {
  return intersection(start, subtract(end, start), a, b, c) <= 1 ||
    faceDistance(start, a, b, c) <= radiusSquared || faceDistance(end, a, b, c) <= radiusSquared ||
    segmentDistance(start, end, a, b) <= radiusSquared || segmentDistance(start, end, b, c) <= radiusSquared ||
    segmentDistance(start, end, c, a) <= radiusSquared;
}

function slabEntry(origin, direction, min, max, maxDistance) {
  let near = 0;
  let far = maxDistance;
  for (let axis = 0; axis < 3; axis += 1) {
    if (!direction[axis]) {
      if (origin[axis] < min[axis] || origin[axis] > max[axis]) return Infinity;
      continue;
    }
    const a = (min[axis] - origin[axis]) / direction[axis];
    const b = (max[axis] - origin[axis]) / direction[axis];
    near = Math.max(near, Math.min(a, b));
    far = Math.min(far, Math.max(a, b));
    if (near > far) return Infinity;
  }
  return near;
}

export class TriangleIndex {
  constructor(vertices) {
    this.vertices = vertices;
    this.indices = Uint32Array.from({ length: vertices.length / 9 }, (_, index) => index * 9);
    this.root = this.build(0, this.indices.length);
  }

  build(start, end) {
    const min = [Infinity, Infinity, Infinity];
    const max = [-Infinity, -Infinity, -Infinity];
    for (let i = start; i < end; i += 1) {
      const offset = this.indices[i];
      for (let axis = 0; axis < 3; axis += 1) {
        const a = this.vertices[offset + axis];
        const b = this.vertices[offset + axis + 3];
        const c = this.vertices[offset + axis + 6];
        min[axis] = Math.min(min[axis], a, b, c);
        max[axis] = Math.max(max[axis], a, b, c);
      }
    }
    if (end - start <= 16) return { min, max, start, end };
    const spans = max.map((value, axis) => value - min[axis]);
    const axis = spans.indexOf(Math.max(...spans));
    const middle = 1.5 * (min[axis] + max[axis]);
    let split = start;
    for (let i = start; i < end; i += 1) {
      const k = this.indices[i] + axis;
      if (this.vertices[k] + this.vertices[k + 3] + this.vertices[k + 6] < middle) {
        const previous = this.indices[split];
        this.indices[split] = this.indices[i];
        this.indices[i] = previous;
        split += 1;
      }
    }
    if (split - start < (end - start) / 8 || end - split < (end - start) / 8) {
      split = Math.floor((start + end) / 2);
    }
    return { min, max, left: this.build(start, split), right: this.build(split, end) };
  }

  triangle(index) {
    const i = this.indices[index];
    const v = this.vertices;
    return [[v[i], v[i + 1], v[i + 2]], [v[i + 3], v[i + 4], v[i + 5]], [v[i + 6], v[i + 7], v[i + 8]]];
  }

  blocked(start, end, radius) {
    const min = start.map((value, axis) => Math.min(value, end[axis]) - radius);
    const max = start.map((value, axis) => Math.max(value, end[axis]) + radius);
    const radiusSquared = radius ** 2;
    const visit = (node) => {
      if (min.some((value, axis) => value > node.max[axis] || max[axis] < node.min[axis])) return false;
      if (node.left) return visit(node.left) || visit(node.right);
      for (let i = node.start; i < node.end; i += 1) {
        if (capsuleHits(start, end, radiusSquared, ...this.triangle(i))) return true;
      }
      return false;
    };
    return visit(this.root);
  }

  ray(origin, direction, maxDistance) {
    let closest = maxDistance;
    let hit = false;
    const visit = (node, entry) => {
      if (entry > closest) return;
      if (node.left) {
        const left = slabEntry(origin, direction, node.left.min, node.left.max, closest);
        const right = slabEntry(origin, direction, node.right.min, node.right.max, closest);
        if (left <= right) {
          visit(node.left, left);
          visit(node.right, right);
        } else {
          visit(node.right, right);
          visit(node.left, left);
        }
        return;
      }
      for (let i = node.start; i < node.end; i += 1) {
        const distance = intersection(origin, direction, ...this.triangle(i));
        if (distance < closest) {
          hit = true;
          closest = distance;
        }
      }
    };
    visit(this.root, slabEntry(origin, direction, this.root.min, this.root.max, closest));
    return hit ? closest : null;
  }
}
