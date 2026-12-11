import {
  FLIGHT_SCHEMA, SpatialFlight, cameraBasis, cameraIntrinsics, createFlightWorld, gridFromWorld,
  poseDuring, relativeViewpoint, restoreReplay, sampleDepth, syntheticScene,
} from './spatial-flight.mjs';
import { drawFlightMap } from './view-renderers.mjs';

const byId = (name) => document.getElementById(name);
const rad = Math.PI / 180;
const runId = () => crypto.randomUUID?.() ?? Array.from(crypto.getRandomValues(new Uint8Array(16)), (value) => value.toString(16).padStart(2, '0')).join('');
const palette = { route: '#70e2c2', observed: '#315f59', visible: '#4f9586' };
const keyboard = {
  w: ['forward', .34], s: ['forward', -.34], a: ['right', -.32], d: ['right', .32],
  r: ['up', .26], f: ['up', -.26], q: ['bodyTurn', -.22], e: ['bodyTurn', .22],
  arrowleft: ['cameraTurn', -.27], arrowright: ['cameraTurn', .27],
  arrowup: ['cameraTilt', .20], arrowdown: ['cameraTilt', -.20],
};

function stringifyPosition(position) {
  return [position.x, position.y, position.z].map((value) => value.toFixed(2)).join(', ');
}

export class SpatialWorkbench {
  constructor({ canvases, map, mapView, observedView, overviewView, targetMarker, cutaway }) {
    Object.assign(this, { canvases, map, mapView, observedView, overviewView, targetMarker, cutaway });
    this.endpoint = document.querySelector('meta[name="smartdronescan-flight-api"]').content;
    this.owner = runId();
    this.generation = 0;
    this.manual = byId('spatialManual');
    this.keyboard = byId('spatialKeyboard');
    this.keys = new Set();
    this.animator = this.animate.bind(this);
    byId('spatialDemo').addEventListener('click', () => this.demo());
    byId('spatialReset').addEventListener('click', () => this.reset());
    byId('spatialLoad').addEventListener('change', (event) => this.load(event.target));
    this.manual.addEventListener('submit', (event) => {
      event.preventDefault();
      const command = Object.fromEntries(Array.from(new FormData(this.manual), ([key, value]) => [key, Number(value)]));
      for (const angle of ['bodyTurn', 'cameraTurn', 'cameraTilt']) command[angle] *= rad;
      this.manualStep(command);
    });
    for (const button of document.querySelectorAll('[data-spatial-nudge]')) {
      button.addEventListener('click', () => {
        const [field, value] = button.dataset.spatialNudge.split(' ');
        this.manualStep({ [field]: Number(value) });
      });
    }
    this.keyboard.addEventListener('keydown', (event) => {
      const key = event.key.toLowerCase();
      if (!keyboard[key]) return;
      event.preventDefault();
      this.keys.add(key);
      if (!this.keyTimer) {
        this.keyTimer = window.setInterval(() => this.keyboardStep(), 55);
      }
    });
    this.keyboard.addEventListener('keyup', (event) => {
      this.keys.delete(event.key.toLowerCase());
      if (!this.keys.size) this.releaseKeys();
    });
    this.keyboard.addEventListener('blur', () => this.releaseKeys());
    window.addEventListener('pagehide', () => this.detach(true));
  }

  get active() { return Boolean(this.flight); }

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
      this.transform = geometry.transform;
      if (!mesh) {
        const model = models.buildSyntheticModel(geometry.vertices, geometry.bounds);
        this.ownedViews = new models.MeshSceneViews(model, { scene: layout, transform: geometry.transform });
        this.views = this.ownedViews;
      }
      this.reset();
      return true;
    } catch (error) {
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
    this.releaseKeys();
    this.stop();
    this.ownedViews?.dispose();
    this.ownedViews = this.views = this.flight = null;
    this.showControls(false);
  }

  releaseKeys() {
    this.keys.clear();
    window.clearInterval(this.keyTimer);
    this.keyTimer = null;
  }

  stop() {
    window.cancelAnimationFrame(this.animation);
    this.animation = null;
    this.demoQueue = null;
    this.replayPlaying = false;
  }

  showControls(active) {
    byId('spatialControls').hidden = !active;
    byId('gridBudget').hidden = byId('taskList').hidden = byId('qualityDetails').hidden = active;
    document.querySelector('a[href="#qualityDetails"]').hidden = active;
    byId('spatialLegend').hidden = !active;
    byId('gridLegend').hidden = active;
    byId('cameraViewport').toggleAttribute('data-mesh', active || Boolean(document.querySelector('#cutawayControl:not([hidden])')));
    byId('export').textContent = active ? 'Export flight replay ↓' : 'Export comparison ↓';
  }

  reset() {
    if (!this.world) return;
    this.stop();
    this.detach();
    this.flight = new SpatialFlight(this.world, this.metadata, runId());
    this.observationId = -1;
    this.lastCommand = null;
    this.reviewTime = null;
    this.readOnly = false;
    this.samples = [];
    this.cachedSampleCount = -1;
    this.claim = true;
    this.nextSyncTime = 0;
    this.capture();
    this.showControls(true);
    const note = byId('scene-note');
    note.removeAttribute('data-error');
    note.textContent = 'Fly to a 3D viewpoint or submit one from a local model.';
    byId('cutawayControl').hidden = false;
    byId('scene-source').textContent = this.metadata.source;
    byId('scene-source').title = this.metadata.source;
    this.status('Ready for a viewpoint.');
    byId('spatialApi').textContent = this.endpoint ? 'Connecting to the local model API…' : 'Use serve_workbench.py to connect a local model.';
    if (this.endpoint) {
      this.poller = window.setInterval(() => this.sync(), 450);
      this.sync();
    }
    this.draw();
  }

  detach(beacon = false) {
    window.clearInterval(this.poller);
    this.poller = null;
    if (!this.endpoint || !this.flight || this.readOnly) return;
    const body = JSON.stringify({ owner: this.owner, runId: this.flight.runId });
    if (beacon) {
      navigator.sendBeacon(this.endpoint + 'detach', new Blob([body], { type: 'application/json' }));
    } else {
      fetch(this.endpoint + 'detach', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body }).catch(() => {});
    }
  }

  status(message, isError = false) {
    const status = byId('spatialStatus');
    status.textContent = message;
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
      camera: { ...cameraBasis(pose), intrinsics: cameraIntrinsics(), depth, rgbDataUrl: this.views.captureSpatial(pose) },
    };
    this.dirty = true;
    this.replayDirty = true;
  }

  async sync() {
    if (this.syncing || !this.flight || this.readOnly || performance.now() < this.nextSyncTime) return;
    this.syncing = true;
    const { flight } = this;
    const body = { owner: this.owner, runId: flight.runId };
    if (this.claim) body.claim = true;
    if (this.dirty || body.claim || flight.segment) {
      body.state = {
        ...this.observation, busy: Boolean(flight.segment || this.demoQueue?.length), lastCommand: this.lastCommand,
        flight: { timeSeconds: flight.timeSeconds, currentPose: flight.pose },
      };
    }
    if (this.replayDirty || body.claim) body.replay = flight.replay();
    this.dirty = this.replayDirty = false;
    try {
      const response = await fetch(this.endpoint + 'sync', {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
        signal: AbortSignal.timeout(5500),
      });
      const data = await response.json();
      if (this.flight !== flight) return;
      if (!response.ok) throw new Error(data.error || 'Local flight API is unavailable.');
      this.claim = false;
      byId('spatialApi').textContent = 'Local model API connected';
      if (data.command && data.command.commandId !== this.lastCommand?.commandId) {
        const { command } = data;
        const stale = command.observationId !== this.observationId || command.runId !== flight.runId;
        this.start(stale ? null : command, command.commandId);
      }
    } catch (error) {
      if (this.flight === flight) {
        byId('spatialApi').textContent = error.message;
        this.dirty = this.replayDirty = this.claim = true;
        this.nextSyncTime = performance.now() + 1800;
      }
    } finally {
      this.syncing = false;
    }
  }

  start(command, modelCommandId = null) {
    const commandId = modelCommandId ?? runId();
    const result = command && !this.readOnly ? this.flight.begin(command, commandId) : { reason: 'The command references an earlier observation.' };
    this.dirty = true;
    if (modelCommandId) this.lastCommand = { commandId, status: result.reason ? 'rejected' : 'accepted', ...(result.reason ? { reason: result.reason } : {}) };
    if (result.reason) {
      this.flight.recordCommand(commandId, 'rejected', modelCommandId ? 'model' : 'workbench', result.reason);
      this.replayDirty = true;
      this.status(result.reason, true);
      return false;
    }
    this.reviewTime = null;
    this.replayPlaying = false;
    this.lastTick = null;
    this.status('Flying to the selected viewpoint.');
    if (!this.animation) this.animation = requestAnimationFrame(this.animator);
    return true;
  }

  manualStep(command) {
    if (!this.flight || this.readOnly || this.demoQueue?.length) return;
    this.start(relativeViewpoint(this.flight.pose, command));
  }

  keyboardStep() {
    if (!this.flight || this.flight.segment || this.readOnly || this.demoQueue?.length) return;
    const motion = {};
    for (const key of this.keys) {
      const [field, value] = keyboard[key];
      motion[field] = (motion[field] ?? 0) + value;
    }
    if (Object.values(motion).some(Boolean)) this.manualStep(motion);
  }

  demo() {
    if (!this.flight || this.flight.segment || this.readOnly) return;
    this.demoQueue = [
      { forward: .66, up: .38, right: .34, cameraTurn: -.55, cameraTilt: -.18 },
      { right: -.61, up: .22, cameraTurn: .8, cameraTilt: .35 },
      { forward: -.58, up: -.22, cameraTurn: .43, cameraTilt: -.25 },
      { forward: .31, right: .41, up: -.28, bodyTurn: -.38, cameraTurn: -.57 },
    ];
    this.demoNext();
  }

  demoNext() {
    if (!this.demoQueue?.length) return false;
    const motion = this.demoQueue.shift();
    const { pose } = this.flight;
    for (const [scale, reverse] of [[1, 1], [.65, -1], [.40, 1], [0, 1]]) {
      const target = relativeViewpoint(pose, {
        ...motion, forward: (motion.forward ?? 0) * scale * reverse,
        right: (motion.right ?? 0) * scale * reverse, up: (motion.up ?? 0) * scale,
      });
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
        if (!this.demoNext()) this.status('Viewpoint reached · ready for the next command.');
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
      const replay = restoreReplay(data, this.world, this.metadata);
      this.detach();
      this.stop();
      this.flight = replay;
      this.readOnly = true;
      this.reviewTime = 0;
      this.samples = [{ timeSeconds: 0, points: sampleDepth(this.world.index, replay.start).points }];
      for (const segment of replay.segments) this.samples.push({ timeSeconds: segment.end, pose: segment.to });
      this.cachedSampleCount = -1;
      byId('spatialApi').textContent = 'Replay file · reset to reconnect the model API';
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

    const yaw = Math.round((pose.bodyYaw + pose.cameraYaw) / rad);
    byId('cameraHeading').textContent = `Yaw ${((yaw + 540) % 360) - 180}° · Pitch ${Math.round(pose.cameraPitch / rad)}°`;
    byId('selectedTask').textContent = `${this.layout.name} · Spatial flight`;
    byId('phase').textContent = flight.segment ? 'In flight' : this.reviewTime !== null ? 'Replay' : 'Ready';
    byId('frameTime').textContent = `XYZ ${stringifyPosition(pose.position)} m · body yaw ${Math.round(pose.bodyYaw / rad)}°`;
    byId('viewerInfo').textContent = `${sampleCount} viewpoint${sampleCount === 1 ? '' : 's'} · ${this.points.length.toLocaleString('en')} depth samples · drag to orbit`;
    byId('sceneInfo').textContent = 'Source geometry and 3D flight path · drag to orbit';
    this.canvases.camera.dataset.position = stringifyPosition(pose.position);
    this.canvases.camera.dataset.heading = String(yaw);
    this.canvases.camera.dataset.pitch = String(Math.round(pose.cameraPitch / rad));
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
    byId('clock').textContent = `${time.toFixed(2)} / ${maxTime.toFixed(2)} s`;
    byId('play').textContent = this.replayPlaying ? 'Pause replay' : 'Play replay';
    byId('export').disabled = !flight.segments.length;
    byId('spatialDemo').disabled = Boolean(flight.segment || this.readOnly);
    byId('spatialLoad').disabled = Boolean(flight.segment);
    for (const control of this.manual.elements) control.disabled = Boolean(flight.segment || this.readOnly);
    for (const button of document.querySelectorAll('[data-spatial-nudge]')) button.disabled = Boolean(flight.segment || this.readOnly);
  }
}
