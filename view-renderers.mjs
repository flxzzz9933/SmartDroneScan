const geometry = new WeakMap();
const WALL_HEIGHT = 1.85;
const CAMERA_HEIGHT = .82;
const FOV = 74 * Math.PI / 180;

export function sceneGeometry(scene) {
  if (!geometry.has(scene)) {
    const { width, height } = scene;
    const blocked = new Uint8Array(width * height);
    for (const { x, y } of scene.obstacles) blocked[y * width + x] = 1;
    const inside = (x, y) => x >= 0 && y >= 0 && x < width && y < height;
    geometry.set(scene, { blocked, inside, solid: (x, y) => !inside(x, y) || blocked[y * width + x] === 1 });
  }
  return geometry.get(scene);
}

export function canvasSurface(canvas) {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return null;
  const ratio = Math.min(window.devicePixelRatio || 1, 2);
  const pixelWidth = Math.round(width * ratio);
  const pixelHeight = Math.round(height * ratio);
  if (canvas.width !== pixelWidth || canvas.height !== pixelHeight) {
    canvas.width = pixelWidth;
    canvas.height = pixelHeight;
  }
  const context = canvas.getContext('2d');
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  context.clearRect(0, 0, width, height);
  return { context, width, height };
}

export function line(context, points, project, color, width, dash = []) {
  if (points.length < 2) return;
  context.beginPath();
  for (const [index, point] of points.entries()) {
    const [x, y] = project(point);
    if (index === 0) context.moveTo(x, y);
    else context.lineTo(x, y);
  }
  context.setLineDash(dash);
  context.strokeStyle = color;
  context.lineWidth = width;
  context.lineCap = 'round';
  context.lineJoin = 'round';
  context.stroke();
  context.setLineDash([]);
}

export function dot(context, x, y, radius, fill, stroke, width = 1) {
  context.beginPath();
  context.arc(x, y, radius, 0, Math.PI * 2);
  context.fillStyle = fill;
  context.fill();
  if (stroke) {
    context.strokeStyle = stroke;
    context.lineWidth = width;
    context.stroke();
  }
}

function polygon(context, points, fill, stroke) {
  context.beginPath();
  for (const [index, [x, y]] of points.entries()) {
    if (index === 0) context.moveTo(x, y);
    else context.lineTo(x, y);
  }
  context.closePath();
  context.fillStyle = fill;
  context.fill();
  if (stroke) {
    context.strokeStyle = stroke;
    context.lineWidth = .65;
    context.stroke();
  }
}

export function drawFlightMap(canvas, run, frame, pose, view, palette) {
  const surface = canvasSurface(canvas);
  if (!surface) return;
  const { context, width, height } = surface;
  const { scene } = run;
  const size = view.zoom * Math.min((width - 24) / scene.width, (height - 14) / scene.height);
  const focus = view.follow ? pose : view.center ?? { x: scene.width / 2, y: scene.height / 2 };
  const left = (width / 2) - focus.x * size + view.panX;
  const top = (height / 2) - focus.y * size + view.panY;
  const center = ({ x, y }) => [left + (x + .5) * size, top + (y + .5) * size];
  const index = ({ x, y }) => y * scene.width + x;
  const { blocked } = sceneGeometry(scene);
  const observed = new Set(frame.observed.map(index));
  const visible = new Set(frame.visible.map(index));

  context.fillStyle = '#0d1922';
  context.fillRect(0, 0, width, height);
  for (let y = 0; y < scene.height; y += 1) {
    for (let x = 0; x < scene.width; x += 1) {
      const cell = y * scene.width + x;
      if (run.support && !run.support[cell]) continue;
      context.fillStyle = blocked[cell] ? '#617586' : visible.has(cell) ? palette.visible
        : observed.has(cell) ? palette.observed : '#243646';
      context.fillRect(left + x * size + .4, top + y * size + .4, size - .8, size - .8);
    }
  }
  context.strokeStyle = '#435a6d';
  context.lineWidth = 1;
  if (!run.support) {
    context.strokeRect(left, top, scene.width * size, scene.height * size);
  } else {
    const supported = (x, y) => x >= 0 && y >= 0 && x < scene.width && y < scene.height && run.support[y * scene.width + x];
    context.strokeStyle = '#a2adc3';
    context.beginPath();
    for (let y = 0; y < scene.height; y += 1) {
      for (let x = 0; x < scene.width; x += 1) {
        if (!supported(x, y)) continue;
        const u = left + x * size;
        const v = top + y * size;
        for (const [dx, dy, x0, y0, x1, y1] of [
          [-1, 0, u, v, u, v + size], [1, 0, u + size, v, u + size, v + size],
          [0, -1, u, v, u + size, v], [0, 1, u, v + size, u + size, v + size],
        ]) {
          if (supported(x + dx, y + dy)) continue;
          context.moveTo(x0, y0);
          context.lineTo(x1, y1);
        }
      }
    }
    context.stroke();
  }
  if (run.spatial) {
    for (const cell of frame.observed) dot(context, ...center(cell), Math.min(2, size * .20), '#74dbca');
  }

  const point = [left + pose.x * size, top + pose.y * size];
  const fovRadius = Math.min(scene.cameraRange * size, 50 * view.zoom);
  const cone = [point];
  for (let part = -5; part <= 5; part += 1) {
    const angle = pose.angle + FOV / 2 * part / 5;
    cone.push([point[0] + Math.cos(angle) * fovRadius, point[1] + Math.sin(angle) * fovRadius]);
  }
  polygon(context, cone, '#92c6ff35', '#92c6ff77');
  const traveled = run.frames.slice(0, frame.step + 1).map((item) => center(item.position));
  traveled.push(point);
  line(context, traveled, (p) => p, '#091618', 3.8);
  line(context, traveled, (p) => p, palette.route, 2.2);
  line(context, [point, ...frame.path.slice(1).map(center)], (p) => p, '#ffd086', 1.45, [3, 4]);
  if (frame.waypoint) {
    const [x, y] = center(frame.waypoint);
    dot(context, x, y, 4.3, '#1a271f', '#ffd086', 1.4);
  }
  const [startX, startY] = center(scene.start);
  dot(context, startX, startY, 2, '#c2d0d6');
  dot(context, ...point, 4.9, '#0e2531', palette.route, 1.4);
  if (run.spatial) {
    line(context, [point, [point[0] + Math.cos(pose.bodyAngle) * 11, point[1] + Math.sin(pose.bodyAngle) * 11]], (p) => p, palette.route, 2.1);
  }
  line(context, [point, [point[0] + Math.cos(pose.angle) * 10, point[1] + Math.sin(pose.angle) * 10]], (p) => p, '#d8eeff', 1.55);
}

export function drawOrbit(canvas, run, frame, pose, view, palette, observedOnly) {
  const surface = canvasSurface(canvas);
  if (!surface) return;
  const { context, width, height } = surface;
  const { scene } = run;
  const { blocked, inside } = sceneGeometry(scene);
  const { angle, follow } = view;
  const center = follow ? pose : view.center ?? { x: scene.width / 2, y: scene.height / 2 };
  const cos = Math.cos(angle);
  const sin = Math.sin(angle);
  const scale = view.zoom * Math.min((width - 21) / (scene.width + scene.height * .45), (height - 12) / (scene.height * .52 + scene.width * .46));
  const project = (x, y, z = 0) => {
    const dx = x - center.x;
    const dy = y - center.y;
    return [width * .5 + (dx * cos - dy * sin) * scale, height * .54 + ((dx * sin + dy * cos) * .50 - z) * scale];
  };
  const tile = (x, y, z = 0) => [project(x, y, z), project(x + 1, y, z), project(x + 1, y + 1, z), project(x, y + 1, z)];
  const observed = new Set(frame.observed.map(({ x, y }) => y * scene.width + x));
  const visible = new Set(frame.visible.map(({ x, y }) => y * scene.width + x));
  const touchesObserved = (x, y) => [[x + 1, y], [x - 1, y], [x, y + 1], [x, y - 1]].some(([a, b]) => inside(a, b) && observed.has(b * scene.width + a));
  const wall = [];
  const backdrop = context.createLinearGradient(0, 0, 0, height);
  backdrop.addColorStop(0, '#0b151f');
  backdrop.addColorStop(1, '#142634');
  context.fillStyle = backdrop;
  context.fillRect(0, 0, width, height);
  polygon(context, [project(0, 0), project(scene.width, 0), project(scene.width, scene.height), project(0, scene.height)], '#13232f', '#405469');
  for (let y = 0; y < scene.height; y += 1) {
    for (let x = 0; x < scene.width; x += 1) {
      const cell = y * scene.width + x;
      if (blocked[cell]) {
        if (!observedOnly || touchesObserved(x, y)) wall.push({ x, y });
        continue;
      }
      const seen = observed.has(cell);
      const fill = visible.has(cell) ? palette.visible : seen ? palette.observed
        : observedOnly ? '#142431' : (x + y) % 2 === 0 ? '#344755' : '#394b58';
      polygon(context, tile(x, y), fill, observedOnly && !seen ? '#1a2b38' : '#1c313b');
    }
  }
  wall.sort((a, b) => (a.x - b.x) * sin + (a.y - b.y) * cos);
  for (const { x, y } of wall) {
    const z = WALL_HEIGHT;
    const nearX = sin >= 0 ? x + 1 : x;
    const nearY = cos >= 0 ? y + 1 : y;
    polygon(context, [project(nearX, y), project(nearX, y + 1), project(nearX, y + 1, z), project(nearX, y, z)], '#324650', '#324650');
    polygon(context, [project(x, nearY), project(x + 1, nearY), project(x + 1, nearY, z), project(x, nearY, z)], '#405963', '#405963');
    polygon(context, tile(x, y, z), observedOnly ? '#608984' : '#7a8d96', '#637883');
  }
  const trip = run.frames.slice(0, frame.step + 1).map(({ position }) => project(position.x + .5, position.y + .5, .06));
  const ground = project(pose.x, pose.y, .06);
  trip.push(ground);
  line(context, trip, (p) => p, palette.route, 1.6);
  if (!observedOnly) {
    const planned = frame.path.slice(1).map(({ x, y }) => project(x + .5, y + .5, .06));
    line(context, [ground, ...planned], (p) => p, '#ffd086', 1.1, [3, 4]);
  }
  if (frame.waypoint) {
    const [x, y] = project(frame.waypoint.x + .5, frame.waypoint.y + .5, .10);
    dot(context, x, y, 3, '#182219', '#ffd086');
  }
  const eye = project(pose.x, pose.y, CAMERA_HEIGHT);
  line(context, [ground, eye], (p) => p, '#e3f5ee', .8, [2, 2]);
  line(context, [eye, project(pose.x + Math.cos(pose.angle) * .8, pose.y + Math.sin(pose.angle) * .8, CAMERA_HEIGHT)], (p) => p, '#a5cbff', 1.4);
  dot(context, ...eye, Math.max(3.25, scale * .16), palette.route, '#14232e');
}

function castRay(scene, pose, dx, dy) {
  const { solid } = sceneGeometry(scene);
  let x = Math.floor(pose.x);
  let y = Math.floor(pose.y);
  const stepX = dx < 0 ? -1 : 1;
  const stepY = dy < 0 ? -1 : 1;
  const deltaX = dx === 0 ? Infinity : Math.abs(1 / dx);
  const deltaY = dy === 0 ? Infinity : Math.abs(1 / dy);
  let nextX = dx === 0 ? Infinity : (dx < 0 ? pose.x - x : x + 1 - pose.x) * deltaX;
  let nextY = dy === 0 ? Infinity : (dy < 0 ? pose.y - y : y + 1 - pose.y) * deltaY;

  while (true) {
    const sideX = nextX < nextY;
    const depth = sideX ? nextX : nextY;
    if (sideX) {
      x += stepX;
      nextX += deltaX;
    } else {
      y += stepY;
      nextY += deltaY;
    }
    if (solid(x, y)) {
      const position = sideX ? pose.y + dy * depth : pose.x + dx * depth;
      return { x, y, depth: Math.max(.025, depth), sideX, offset: position - Math.floor(position) };
    }
  }
}

const WALL_TINTS = {
  studio: [186, 193, 186],
  warehouse: [139, 161, 168],
  offices: [192, 182, 160],
};

export function drawCamera(canvas, scene, frame, pose, showTarget) {
  const surface = canvasSurface(canvas);
  if (!surface) return;
  const { context, width, height } = surface;
  const horizon = height * .45;
  const mid = width * .5;
  const focal = mid / Math.tan(FOV / 2);
  const cos = Math.cos(pose.angle);
  const sin = Math.sin(pose.angle);
  const transform = (x, y) => [(x - pose.x) * cos + (y - pose.y) * sin, -(x - pose.x) * sin + (y - pose.y) * cos];

  const ceiling = context.createLinearGradient(0, 0, 0, horizon);
  ceiling.addColorStop(0, '#8e9d9e');
  ceiling.addColorStop(1, '#334750');
  context.fillStyle = ceiling;
  context.fillRect(0, 0, width, horizon + 1);
  const floor = context.createLinearGradient(0, horizon, 0, height);
  floor.addColorStop(0, '#293e49');
  floor.addColorStop(1, '#687981');
  context.fillStyle = floor;
  context.fillRect(0, horizon, width, height - horizon);

  const floorLine = (a, b, z, color) => {
    let [d0, r0] = transform(...a);
    let [d1, r1] = transform(...b);
    const near = .08;
    if (d0 < near && d1 < near) return;
    if (d0 < near) {
      r0 += (r1 - r0) * (near - d0) / (d1 - d0);
      d0 = near;
    }
    if (d1 < near) {
      r1 += (r0 - r1) * (near - d1) / (d0 - d1);
      d1 = near;
    }
    const offset = (CAMERA_HEIGHT - z) * focal;
    line(context, [[mid + r0 * focal / d0, horizon + offset / d0], [mid + r1 * focal / d1, horizon + offset / d1]], (p) => p, color, .62);
  };
  for (let x = 0; x <= scene.width; x += 1) {
    floorLine([x, 0], [x, scene.height], 0, '#283a4693');
    if (x % 3 === 0) floorLine([x, 0], [x, scene.height], WALL_HEIGHT, '#d6e1de55');
  }
  for (let y = 0; y <= scene.height; y += 1) {
    floorLine([0, y], [scene.width, y], 0, '#283a4693');
    if (y % 3 === 0) floorLine([0, y], [scene.width, y], WALL_HEIGHT, '#d6e1de55');
  }

  const tint = WALL_TINTS[scene.id];
  for (let x = 0; x < width; x += 2) {
    const side = (x + 1 - mid) / focal;
    const hit = castRay(scene, pose, cos - side * sin, sin + side * cos);
    const scale = focal / hit.depth;
    const top = horizon - (WALL_HEIGHT - CAMERA_HEIGHT) * scale;
    const bottom = horizon + CAMERA_HEIGHT * scale;
    const variation = ((hit.x * 7 + hit.y * 3 + 90) % 4) * .02;
    const seam = hit.offset < .025 || hit.offset > .985 ? .82 : 1;
    const light = Math.max(.30, 1.05 - hit.depth * .042) * (hit.sideX ? .79 : .96) * seam + variation;
    context.fillStyle = 'rgb(' + tint.map((value) => Math.round(value * light)).join(',') + ')';
    context.fillRect(x, top, 2, bottom - top);
    context.fillStyle = '#1b303653';
    context.fillRect(x, top + .045 * scale, 2, .020 * scale);
    context.fillRect(x, bottom - .08 * scale, 2, .08 * scale);
    context.fillStyle = '#d4ded040';
    context.fillRect(x, bottom - .44 * scale, 2, .017 * scale);
  }

  if (showTarget && frame.waypoint) {
    const { x, y } = frame.waypoint;
    const [depth, right] = transform(x + .5, y + .5);
    if (depth > .25 && Math.abs(right / depth) <= Math.tan(FOV / 2)) {
      const blocker = castRay(scene, pose, (x + .5 - pose.x) / depth, (y + .5 - pose.y) / depth);
      if (blocker.depth > depth) {
        const marker = [mid + right * focal / depth, horizon + .43 * focal / depth];
        dot(context, ...marker, 5.5, '#182929', '#ffd086', 1.6);
        dot(context, ...marker, 1.5, '#ffd086');
      }
    }
  }
  const vignette = context.createRadialGradient(mid, height * .51, height * .20, mid, height * .51, width * .62);
  vignette.addColorStop(0, '#10212a00');
  vignette.addColorStop(1, '#10212a30');
  context.fillStyle = vignette;
  context.fillRect(0, 0, width, height);
}
