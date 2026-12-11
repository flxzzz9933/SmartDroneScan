import {
  FLIGHT_SCHEMA, SpatialFlight, cameraBasis, cameraIntrinsics, createFlightWorld, gridFromWorld,
  poseDuring, relativeViewpoint, restoreReplay, sampleDepth, syntheticScene,
} from './spatial-flight.mjs';
import { drawFlightMap } from './view-renderers.mjs';

const byId = (name) => document.getElementById(name);
const rad = Math.PI / 180;
const headingDegrees = (yaw) => ((Math.round(yaw / rad) + 540) % 360) - 180;
const runId = () => crypto.randomUUID?.() ?? Array.from(crypto.getRandomValues(new Uint8Array(16)), (value) => value.toString(16).padStart(2, '0')).join('');
const palette = { route: '#70e2c2', observed: '#315f59', visible: '#4f9586' };
const keyboard = {
  w: ['forward', .25], s: ['forward', -.25], a: ['right', -.25], d: ['right', .25],
  r: ['up', .20], f: ['up', -.20], q: ['bodyTurn', -.28], e: ['bodyTurn', .28],
  arrowleft: ['cameraTurn', -.30], arrowright: ['cameraTurn', .30],
  arrowup: ['cameraTilt', .24], arrowdown: ['cameraTilt', -.24],
};

function stringifyPosition(position) {
  return [position.x, position.y, position.z].map((value) => value.toFixed(2)).join(', ');
}

export class SpatialWorkbench {
  constructor({ canvases, map, mapView, observedView, overviewView, targetMarker, cutaway, onFrame }) {
    Object.assign(this, { canvases, map, mapView, observedView, overviewView, targetMarker, cutaway, onFrame });
    this.endpoint = document.querySelector('meta[name="smartdronescan-flight-api"]').content;
    if (this.endpoint) {
      const address = byId('bridgeEndpoint');
      const endpoint = new URL(this.endpoint, location.href);
      address.querySelector('code').textContent = endpoint.href;
      address.hidden = false;
      const examples = byId('controllerExample');
      examples.hidden = false;
      for (const example of examples.querySelectorAll('input')) {
        const policy = example.dataset.policy ? ` --policy ${example.dataset.policy}` : '';
        example.value = `python examples/spatial-strategy.py --url "${endpoint.origin}" --steps 6${policy}`;
        example.addEventListener('focus', () => example.select());
      }
    }
    this.owner = runId();
    this.generation = 0;
    this.controlMode = 'manual';
    this.gimbal = true;
    this.keys = new Set();
    this.taps = new Set();
    this.look = { yaw: 0, pitch: 0 };
    this.animator = this.animate.bind(this);
    const { camera } = canvases;
    byId('spatialDemo').addEventListener('click', () => this.demo());
    byId('spatialReset').addEventListener('click', () => this.reset());
    byId('spatialLoad').addEventListener('change', (event) => this.load(event.target));
    byId('openReplay').addEventListener('click', () => byId('spatialLoad').click());
    byId('gimbalToggle').addEventListener('click', () => this.toggleGimbal());
    byId('connectAlgorithm').addEventListener('click', () => {
      if (this.connection) this.detach();
      else this.connect();
    });
    byId('spatialKeyboard').addEventListener('click', () => camera.focus());
    camera.addEventListener('keydown', (event) => {
      const key = event.key.toLowerCase();
      if (!this.canPilot || !Object.hasOwn(keyboard, key) || event.altKey || event.metaKey || event.ctrlKey || event.isComposing) return;
      event.preventDefault();
      if (!this.gimbal && (key === 'arrowup' || key === 'arrowdown')) return;
      if (!event.repeat) this.taps.add(key);
      this.keys.add(key);
      this.schedulePilot();
    });
    camera.addEventListener('keyup', (event) => {
      this.keys.delete(event.key.toLowerCase());
    });
    camera.addEventListener('pointerdown', (event) => {
      if (!this.canPilot || event.button !== 0 || this.pointer) return;
      camera.focus({ preventScroll: true });
      this.pointer = { id: event.pointerId, x: event.clientX, y: event.clientY };
      camera.setPointerCapture(event.pointerId);
    });
    camera.addEventListener('pointermove', (event) => {
      const pointer = this.pointer;
      if (pointer?.id !== event.pointerId || !this.canPilot) return;
      this.look.yaw += (event.clientX - pointer.x) * .008;
      if (this.gimbal) this.look.pitch -= (event.clientY - pointer.y) * .008;
      pointer.x = event.clientX;
      pointer.y = event.clientY;
      this.schedulePilot();
    });
    camera.addEventListener('pointercancel', () => this.releaseInputs());
    camera.addEventListener('lostpointercapture', () => { this.pointer = null; });
    camera.addEventListener('blur', () => this.releaseInputs());
    window.addEventListener('blur', () => this.releaseInputs());
    document.addEventListener('visibilitychange', () => { if (document.hidden) this.releaseInputs(); });
    window.addEventListener('pagehide', () => this.detach(true));
  }

  get active() { return Boolean(this.flight); }
  get live() { return Boolean(this.flight && !this.readOnly && this.reviewTime === null && !this.loadingScene); }
  get canPilot() { return this.live && this.controlMode === 'manual' && !this.demoQueue; }

  setControlMode(mode) {
    if (this.controlMode === mode) return;
    this.controlMode = mode;
    if (this.flight) this.reset();
  }

  setSceneLoading(loading) {
    this.loadingScene = loading;
    if (loading) {
      this.releaseInputs();
      this.detach();
    }
    if (this.flight) this.draw();
  }

  async open(input) {
    this.close();
    const generation = this.generation;
    const { layout, mesh } = input;
    byId('scene-note').textContent = 'Preparing geometry and camera observations…';
    try {
      const models = await import('./scene-model.mjs');
      const navigationTools = await import('./scene-navigation.mjs');
      if (this.generation !== generation) return false;
      let geometry;
      if (mesh) {
        const { model } = mesh.views;
        const { min, max } = model.bounds;
        const detail = ({ x, y, z }) => ({ x, y, z });
        geometry = {
          transform: mesh.navigation.transform,
          vertices: mesh.triangles ?? models.collectSceneTriangles(model.root, navigationTools.MAX_NAVIGATION_TRIANGLES),
          bounds: { min: detail(min), max: detail(max) },
        };
        this.metadata = { id: layout.id, name: layout.name, source: mesh.source, fingerprint: model.fingerprint };
        this.views = mesh.views;
      } else {
        geometry = syntheticScene(layout);
        this.metadata = { id: layout.id, name: layout.name, source: 'Synthetic scene', fingerprint: `synthetic-v1-${layout.id}` };
      }
      this.world = createFlightWorld(layout, geometry.transform, geometry.bounds, geometry.vertices);
      this.layout = layout;
      this.mesh = mesh;
      this.transform = geometry.transform;
      if (!mesh) {
        const model = models.buildSyntheticModel(geometry.vertices, geometry.bounds);
        this.ownedViews = new models.MeshSceneViews(model, { scene: layout, transform: geometry.transform });
        this.views = this.ownedViews;
      }
      this.reset();
      return true;
    } catch (error) {
      if (this.generation !== generation) return false;
      this.close();
      const note = byId('scene-note');
      note.dataset.error = '';
      note.textContent = `Spatial flight could not start: ${error.message}`;
      return false;
    }
  }

  close() {
    this.generation += 1;
    this.detach();
    this.releaseInputs();
    this.stop();
    this.ownedViews?.dispose();
    this.ownedViews = this.views = this.flight = null;
    this.world = null;
    this.reconstructions = [];
    this.showControls(false);
  }

  releaseInputs() {
    this.keys.clear();
    this.taps.clear();
    this.look.yaw = this.look.pitch = 0;
    if (this.pointer) {
      const { camera } = this.canvases;
      const { id } = this.pointer;
      if (camera.hasPointerCapture(id)) camera.releasePointerCapture(id);
      this.pointer = null;
    }
    window.clearTimeout(this.pilotTimer);
    this.pilotTimer = null;
  }

  stop() {
    window.cancelAnimationFrame(this.animation);
    this.animation = null;
    this.demoQueue = null;
    this.replayPlaying = false;
  }

  showControls(active) {
    byId('spatialControls').hidden = !active || this.controlMode !== 'manual';
    byId('externalControls').hidden = !active || this.controlMode !== 'external';
    byId('gimbalToggle').hidden = byId('spatialReset').hidden = byId('openReplay').hidden = !active;
    if (!active) {
      this.canvases.camera.removeAttribute('tabindex');
      this.canvases.camera.removeAttribute('aria-describedby');
      byId('cameraViewport').removeAttribute('data-pilot');
      byId('spatialKeys').hidden = true;
      byId('spatialStatus').textContent = '';
    }
    byId('spatialLegend').hidden = !active;
    byId('gridLegend').hidden = active;
    byId('cameraViewport').toggleAttribute('data-mesh', active || Boolean(document.querySelector('#cutawayControl:not([hidden])')));
    byId('export').textContent = active ? 'Export replay' : 'Export comparison';
  }

  reset() {
    if (!this.world) return;
    this.stop();
    this.releaseInputs();
    this.detach();
    const world = this.gimbal ? this.world : this.levelStartWorld;
    this.flight = new SpatialFlight(world, this.metadata, runId());
    this.reconstructions = [];
    this.observationId = -1;
    this.lastCommand = null;
    this.reviewTime = null;
    this.readOnly = false;
    this.samples = [];
    this.cachedSampleCount = -1;
    this.capture();
    this.showControls(true);
    const note = byId('scene-note');
    note.removeAttribute('data-error');
    note.textContent = this.controlMode === 'manual' ? 'Fly from the Drone camera in window 3.' : 'Send spatial viewpoints from a separate algorithm process.';
    byId('cutawayControl').hidden = false;
    byId('scene-source').textContent = this.metadata.source;
    byId('scene-source').title = this.metadata.source;
    this.status('');
    this.updateConnection();
    this.draw();
  }

  connect() {
    if (!this.endpoint || this.controlMode !== 'external' || !this.live || this.connection || this.flight.segment) return;
    const connection = { runId: this.flight.runId, claim: true, nextSyncTime: 0, state: 'Connecting to the local bridge…' };
    this.connection = connection;
    this.captureRGB();
    connection.poller = window.setInterval(() => this.sync(), 450);
    this.updateConnection();
    this.sync();
  }

  detach(beacon = false) {
    const { connection } = this;
    if (!connection) return;
    this.connection = null;
    window.clearInterval(connection.poller);
    const body = JSON.stringify({ owner: this.owner, runId: connection.runId });
    if (beacon) {
      navigator.sendBeacon(this.endpoint + 'detach', new Blob([body], { type: 'application/json' }));
    } else {
      const previouslyClosing = this.closingConnection;
      this.closingConnection = Promise.all([previouslyClosing, connection.request?.catch(() => {})]).then(() => (
        fetch(this.endpoint + 'detach', {
          method: 'POST', headers: { 'Content-Type': 'application/json' }, body, signal: AbortSignal.timeout(3000),
        }).catch(() => {})
      ));
      this.updateConnection();
    }
  }

  updateConnection() {
    const button = byId('connectAlgorithm');
    button.textContent = this.connection ? 'Disable controller' : 'Enable controller';
    button.disabled = !this.connection && (!this.endpoint || !this.live || Boolean(this.flight?.segment));
    const status = byId('spatialApi');
    const message = this.connection?.state ?? (this.endpoint ? 'Controller disabled' : 'Start the local workbench server to connect a controller.');
    if (status.textContent !== message) status.textContent = message;
    status.toggleAttribute('data-error', Boolean(this.connection?.error));
  }

  status(message, isError = false) {
    const status = byId('spatialStatus');
    if (status.textContent !== message) status.textContent = message;
    status.toggleAttribute('data-error', isError);
  }

  capture() {
    const { flight } = this;
    const { pose, timeSeconds } = flight;
    const { depth, points } = sampleDepth(this.world.index, pose);
    this.samples.push({ timeSeconds, points });
    this.observationId += 1;
    this.observation = {
      schema: FLIGHT_SCHEMA, runId: flight.runId, scene: flight.scene, observationId: this.observationId, timeSeconds, pose,
      camera: { ...cameraBasis(pose), intrinsics: cameraIntrinsics(), depth },
    };
    if (this.connection) this.captureRGB();
    this.dirty = true;
    this.replayDirty = true;
  }

  captureRGB() {
    this.observation.camera.rgbDataUrl ??= this.views.captureSpatial(this.observation.pose);
  }

  async sync() {
    const { connection } = this;
    if (!connection || connection.request || this.readOnly || performance.now() < connection.nextSyncTime) return;
    const { flight } = this;
    const request = (async () => {
      await this.closingConnection;
      if (this.connection !== connection) return;
      const body = { owner: this.owner, runId: flight.runId, controlMode: 'external' };
      if (connection.claim) body.claim = true;
      if (this.dirty || body.claim || flight.segment) {
        body.state = {
          ...this.observation, busy: Boolean(flight.segment || !this.live), lastCommand: this.lastCommand,
          gimbalEnabled: this.gimbal, flight: { timeSeconds: flight.timeSeconds, currentPose: flight.pose },
        };
      }
      if (this.replayDirty || body.claim) body.replay = flight.replay();
      this.dirty = this.replayDirty = false;
      const response = await fetch(this.endpoint + 'sync', {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
        signal: AbortSignal.timeout(5500),
      });
      const data = await response.json();
      if (!response.ok) throw new Error(data.error || 'Local flight API is unavailable.');
      return data;
    })();
    connection.request = request;
    try {
      const data = await request;
      if (this.connection !== connection || this.flight !== flight || this.controlMode !== 'external') return;
      connection.claim = connection.error = false;
      const { strategy } = data;
      connection.state = strategy?.status === 'connected'
        ? `Controller connected · ${strategy.name || 'External strategy'}`
        : strategy?.status === 'disconnected'
          ? 'Controller disconnected · waiting for strategy'
          : 'Bridge ready · waiting for strategy';
      if (data.command && data.command.commandId !== this.lastCommand?.commandId) {
        const { command } = data;
        const stale = command.observationId !== this.observationId || command.runId !== flight.runId;
        this.start(stale ? null : this.gimbalPose(command), command.commandId);
      }
      if (Array.isArray(data.reconstructions)) {
        this.reconstructions = data.reconstructions;
        this.onFrame?.({ runId: flight.runId, time: this.displayed.time, reconstructions: this.reconstructions });
      }
    } catch (error) {
      if (this.connection === connection) {
        connection.state = error.message;
        connection.error = this.dirty = this.replayDirty = connection.claim = true;
        connection.nextSyncTime = performance.now() + 1800;
      }
    } finally {
      connection.request = null;
      if (this.connection === connection) this.updateConnection();
    }
  }

  start(command, modelCommandId = null) {
    const commandId = modelCommandId ?? runId();
    const result = !this.live ? { reason: 'The flight is reviewing a recording or changing scenes.' }
      : !command ? { reason: 'The command references an earlier observation.' }
      : this.flight.begin(command, commandId);
    this.dirty = true;
    if (modelCommandId) this.lastCommand = { commandId, status: result.reason ? 'rejected' : 'accepted', ...(result.reason ? { reason: result.reason } : {}) };
    if (result.reason) {
      this.flight.recordCommand(commandId, 'rejected', modelCommandId ? 'model' : 'workbench', result.reason);
      this.replayDirty = true;
      this.status(result.reason, true);
      return false;
    }
    this.lastTick = null;
    this.status('');
    if (!this.animation) this.animation = requestAnimationFrame(this.animator);
    return true;
  }

  gimbalPose(pose) {
    return this.gimbal ? pose : { ...pose, cameraYaw: 0, cameraPitch: 0 };
  }

  get levelStartWorld() {
    return { ...this.world, start: { ...this.world.start, cameraYaw: 0, cameraPitch: 0 } };
  }

  toggleGimbal() {
    if (!this.live || this.flight.segment) return;
    const { pose } = this.flight;
    if (this.gimbal && (pose.cameraYaw || pose.cameraPitch)
        && !this.start({ ...pose, cameraYaw: 0, cameraPitch: 0 })) return;
    this.gimbal = !this.gimbal;
    this.releaseInputs();
    this.dirty = true;
    this.draw();
  }

  schedulePilot(delay = 0) {
    if (!this.canPilot || this.flight.segment || this.pilotTimer) return;
    this.pilotTimer = window.setTimeout(() => {
      this.pilotTimer = null;
      this.pilotStep();
    }, delay);
  }

  pilotStep() {
    if (!this.canPilot || this.flight.segment) return;
    const motion = {};
    for (const key of new Set([...this.keys, ...this.taps])) {
      const [axis, value] = keyboard[key];
      if (!this.gimbal && axis === 'cameraTilt') continue;
      const field = !this.gimbal && axis === 'cameraTurn' ? 'bodyTurn' : axis;
      motion[field] = (motion[field] ?? 0) + value;
    }
    this.taps.clear();
    // Large drag gestures are applied over multiple collision-checked steps.
    const yaw = Math.max(-.52, Math.min(.52, this.look.yaw));
    const pitch = Math.max(-.42, Math.min(.42, this.look.pitch));
    this.look.yaw -= yaw;
    this.look.pitch -= pitch;
    const yawAxis = this.gimbal ? 'cameraTurn' : 'bodyTurn';
    motion[yawAxis] = (motion[yawAxis] ?? 0) + yaw;
    if (this.gimbal) motion.cameraTilt = (motion.cameraTilt ?? 0) + pitch;
    if (!Object.values(motion).some(Boolean)) return;
    const { pose } = this.flight;
    const target = this.gimbalPose(relativeViewpoint(pose, motion));
    if (['x', 'y', 'z'].every((axis) => Math.abs(target.position[axis] - pose.position[axis]) < 1e-8)
        && ['bodyYaw', 'cameraYaw', 'cameraPitch'].every((axis) => Math.abs(target[axis] - pose[axis]) < 1e-8)) return;
    if (!this.start(target) && (this.keys.size || this.look.yaw || this.look.pitch)) this.schedulePilot(160);
  }

  demo() {
    if (!this.canPilot || this.flight.segment) return;
    this.releaseInputs();
    this.demoQueue = [
      { forward: .66, up: .38, right: .34, cameraTurn: -.55, cameraTilt: -.18 },
      { right: -.61, up: .22, cameraTurn: .8, cameraTilt: .35 },
      { forward: -.58, up: -.22, cameraTurn: .43, cameraTilt: -.25 },
      { forward: .31, right: .41, up: -.28, bodyTurn: -.38, cameraTurn: -.57 },
    ];
    this.demoNext();
  }

  demoNext() {
    if (!this.demoQueue?.length || !this.live) {
      this.demoQueue = null;
      return false;
    }
    const motion = this.demoQueue.shift();
    const { pose } = this.flight;
    for (const [scale, reverse] of [[1, 1], [.65, -1], [.40, 1], [0, 1]]) {
      const target = this.gimbalPose(relativeViewpoint(pose, {
        ...motion, forward: (motion.forward ?? 0) * scale * reverse,
        right: (motion.right ?? 0) * scale * reverse, up: (motion.up ?? 0) * scale,
      }));
      if (!this.flight.plan(target).reason) return this.start(target);
    }
    this.demoQueue = null;
    return false;
  }

  animate(now) {
    this.animation = null;
    const elapsed = this.lastTick === null ? 0 : Math.min(.10, (now - this.lastTick) / 1000);
    this.lastTick = now;
    if (this.flight.segment) {
      const { commandId } = this.flight.segment;
      if (this.flight.advance(elapsed)) {
        const model = this.lastCommand?.commandId === commandId;
        if (model) this.lastCommand = { commandId, status: 'arrived' };
        this.flight.recordCommand(commandId, 'arrived', model ? 'model' : 'workbench');
        this.capture();
        if (!this.demoNext()) {
          this.status('');
          if (this.keys.size || this.taps.size || this.look.yaw || this.look.pitch) this.schedulePilot();
        }
      }
    } else if (this.replayPlaying) {
      this.reviewTime = Math.min(this.flight.timeSeconds, this.reviewTime + elapsed * Number(byId('speed').value));
      if (this.reviewTime >= this.flight.timeSeconds) this.replayPlaying = false;
    }
    if (!this.lastPaint || now - this.lastPaint >= 48 || !this.flight.segment) {
      this.draw();
      this.lastPaint = now;
    }
    if ((this.flight.segment || this.replayPlaying) && !this.animation) this.animation = requestAnimationFrame(this.animator);
  }

  scrub(time) {
    if (!this.flight || this.flight.segment) return;
    this.releaseInputs();
    this.dirty = true;
    this.replayPlaying = false;
    const end = this.flight.timeSeconds;
    // The native range input can round its numeric maximum when serializing the value.
    this.reviewTime = time >= end - 1e-9 ? end : Math.max(0, time);
    this.draw();
  }

  jump(direction) {
    if (!this.flight) return;
    if (!direction) {
      this.reviewTime = null;
      this.replayPlaying = false;
      this.dirty = true;
      this.draw();
      return;
    }
    const time = this.reviewTime ?? this.flight.timeSeconds;
    const stops = [0, ...this.flight.segments.map(({ end }) => end)];
    const next = direction > 0 ? stops.find((stop) => stop > time + 1e-5) : stops.reverse().find((stop) => stop < time - 1e-5);
    if (next !== undefined) this.scrub(next);
  }

  playback() {
    if (!this.flight || this.flight.segment || !this.flight.segments.length) return;
    if (this.replayPlaying) {
      this.replayPlaying = false;
      this.draw();
      return;
    }
    if (this.reviewTime === null || this.reviewTime >= this.flight.timeSeconds - 1e-5) this.reviewTime = 0;
    this.releaseInputs();
    this.dirty = true;
    this.lastTick = null;
    this.replayPlaying = true;
    this.draw();
    if (!this.animation) this.animation = requestAnimationFrame(this.animator);
  }

  get displayed() {
    const { flight, reviewTime } = this;
    const time = reviewTime ?? flight.timeSeconds;
    const segment = reviewTime === null ? flight.segment : flight.segments.find(({ end }) => end >= time);
    return { time, segment, pose: reviewTime === null || !segment ? flight.pose : poseDuring(segment, time) };
  }

  get projectedPose() {
    const { pose } = this.displayed;
    return { ...gridFromWorld(this.transform, pose.position), angle: pose.bodyYaw + pose.cameraYaw, bodyAngle: pose.bodyYaw };
  }

  async load(input) {
    const file = input.files[0];
    input.value = '';
    if (!file || !this.flight || this.flight.segment) return;
    if (file.size > 1024 * 1024) {
      this.status('Choose a spatial flight replay below 1 MiB.', true);
      return;
    }
    const active = this.flight;
    try {
      const data = JSON.parse(await file.text());
      if (this.flight !== active || this.flight.segment) return;
      const initial = data?.initialPose;
      const world = initial?.cameraYaw === 0 && initial.cameraPitch === 0 ? this.levelStartWorld : this.world;
      const replay = restoreReplay(data, world, this.metadata);
      this.detach();
      this.releaseInputs();
      this.stop();
      this.flight = replay;
      this.reconstructions = [];
      this.readOnly = true;
      this.reviewTime = 0;
      this.samples = [{ timeSeconds: 0, points: sampleDepth(this.world.index, replay.start).points }];
      for (const segment of replay.segments) this.samples.push({ timeSeconds: segment.end, pose: segment.to });
      this.cachedSampleCount = -1;
      this.status('Replay loaded. Play or drag the timeline.');
      this.draw();
    } catch (error) {
      this.status(error.message, true);
    }
  }

  draw() {
    const { flight } = this;
    if (!flight) return;
    const { time, segment, pose } = this.displayed;
    const sampleCount = this.samples.filter(({ timeSeconds }) => timeSeconds <= time + 1e-6).length;
    if (this.cachedSampleCount !== sampleCount) {
      this.cachedSampleCount = sampleCount;
      this.points = this.samples.slice(0, sampleCount).flatMap((sample) => {
        sample.points ??= sampleDepth(this.world.index, sample.pose).points;
        return sample.points;
      });
      this.mapHits = [...new Map(this.points.map((position) => {
        const projected = gridFromWorld(this.transform, position);
        const x = Math.floor(projected.x);
        const y = Math.floor(projected.y);
        return [y * this.layout.width + x, { x, y }];
      })).values()].filter(({ x, y }) => x >= 0 && y >= 0 && x < this.layout.width && y < this.layout.height);
    }
    const head = this.projectedPose;
    const track = [flight.start.position, ...flight.segments.filter(({ end }) => end <= time + 1e-6).map(({ to }) => to.position)];
    const gridCenter = (position) => {
      const { x, y } = gridFromWorld(this.transform, position);
      return { x: x - .5, y: y - .5 };
    };
    const target = this.targetMarker.checked && segment && time < segment.end ? segment.to.position : null;
    const trail = track.map((position) => ({ position: gridCenter(position) }));
    const frame = { step: trail.length - 1, observed: this.mapHits, visible: [], waypoint: target && gridCenter(target), path: target ? [head, gridCenter(target)] : [] };
    drawFlightMap(this.map, { scene: this.layout, frames: trail, spatial: true }, frame, head, this.mapView, palette);
    this.views.drawSpatial(pose, track, this.points, target, this.canvases, this.observedView, this.overviewView, this.cutaway.checked);

    const yaw = headingDegrees(pose.bodyYaw + pose.cameraYaw);
    const bodyYaw = headingDegrees(pose.bodyYaw);
    const pitch = Math.round(pose.cameraPitch / rad);
    byId('cameraHeading').textContent = `Body ${bodyYaw}° · camera yaw ${yaw}° · pitch ${pitch}°`;
    byId('selectedTask').textContent = this.layout.name;
    byId('phase').textContent = this.loadingScene ? 'Loading' : flight.segment ? 'In flight' : !this.live ? 'Replay' : 'Live';
    byId('frameTime').textContent = `XYZ ${stringifyPosition(pose.position)} m${this.live ? '' : ' · replay'}`;
    byId('viewerInfo').textContent = `${sampleCount} viewpoint${sampleCount === 1 ? '' : 's'} · ${this.points.length.toLocaleString('en')} depth samples · drag to orbit`;
    byId('sceneInfo').textContent = 'Source geometry and 3D flight path · drag to orbit';
    delete this.canvases.camera.dataset.step;
    this.canvases.camera.dataset.position = stringifyPosition(pose.position);
    this.canvases.camera.dataset.heading = String(yaw);
    this.canvases.camera.dataset.bodyYaw = String(bodyYaw);
    this.canvases.camera.dataset.pitch = String(pitch);
    this.canvases.camera.setAttribute('aria-label', `Drone camera at XYZ ${stringifyPosition(pose.position)} meters`);
    this.canvases.overview.setAttribute('aria-label', `${this.layout.name} geometry, drone, and 3D route`);
    this.canvases.observed.setAttribute('aria-label', `${this.points.length} observed depth samples in 3D`);
    const scrubber = byId('scrubber');
    scrubber.step = 'any';
    const maxTime = flight.segment?.end ?? flight.timeSeconds;
    scrubber.max = maxTime;
    scrubber.value = time;
    scrubber.setAttribute('aria-valuetext', `${time.toFixed(2)} seconds of ${maxTime.toFixed(2)}`);
    scrubber.disabled = byId('play').disabled = Boolean(flight.segment) || !flight.segments.length;
    byId('previous').disabled = Boolean(flight.segment) || time <= 0;
    byId('next').disabled = Boolean(flight.segment) || time >= maxTime - 1e-5;
    byId('latest').disabled = Boolean(flight.segment) || (!this.readOnly && this.reviewTime === null) || (this.readOnly && time >= maxTime);
    byId('latest').textContent = this.readOnly ? 'Last frame' : 'Return to live';
    byId('clock').textContent = `${time.toFixed(2)} / ${maxTime.toFixed(2)} s`;
    byId('play').textContent = this.replayPlaying ? 'Pause replay' : 'Play replay';
    byId('export').disabled = !flight.segments.length;
    const piloting = this.canPilot;
    byId('spatialDemo').disabled = Boolean(flight.segment) || !piloting;
    byId('spatialKeyboard').disabled = !piloting;
    byId('spatialLoad').disabled = byId('openReplay').disabled = Boolean(flight.segment || this.loadingScene);
    byId('spatialReset').disabled = Boolean(this.loadingScene);
    const gimbal = byId('gimbalToggle');
    const label = this.gimbal ? 'Gimbal on' : 'Gimbal off';
    if (gimbal.textContent !== label) gimbal.textContent = label;
    gimbal.setAttribute('aria-pressed', String(this.gimbal));
    gimbal.disabled = !this.live || Boolean(flight.segment);
    gimbal.title = this.gimbal ? 'Camera yaw and pitch are independent of the drone body' : 'Camera follows body heading and stays level';
    this.canvases.camera.tabIndex = piloting ? 0 : -1;
    byId('cameraViewport').toggleAttribute('data-pilot', piloting);
    const keys = byId('spatialKeys');
    keys.hidden = !piloting;
    if (piloting) {
      this.canvases.camera.setAttribute('aria-describedby', keys.id);
      keys.textContent = this.gimbal
        ? 'WASD move · R/F climb/descend · Q/E turn body · drag or arrows aim camera'
        : 'WASD move · R/F climb/descend · Q/E or drag left/right turn body · camera level';
    } else {
      this.canvases.camera.removeAttribute('aria-describedby');
    }
    this.updateConnection();
    this.onFrame?.({ runId: flight.runId, time, reconstructions: this.reconstructions });
  }
}
