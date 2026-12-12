import {
  FLIGHT_SCHEMA, SpatialFlight, cameraBasis, cameraIntrinsics, createFlightWorld, gridFromWorld,
  poseDuring, relativeViewpoint, restoreReplay, sampleDepth, syntheticScene,
} from './spatial-flight.mjs';
import { drawFlightMap } from './view-renderers.mjs';
import {
  OnlineNBV, ObservationMetrics, DEFAULT_RECIPE, EXAMPLE_NAME, EXAMPLE_VIEWPOINTS, RECIPE_NAME,
  parseWaypointRecipe, runExampleAlgorithm,
} from './example-algorithm.mjs';
import { combineRgbdSurfaces, rgbdSurface } from './rgbd-surface.mjs';

const byId = (name) => document.getElementById(name);

export function trainingSamples(samples, time) {
  const last = samples.findLastIndex(({ timeSeconds }) => timeSeconds <= time);
  const count = Math.min(last + 1, 13);
  return Array.from({ length: count }, (_, i) => {
    const observationId = Math.round(i * last / Math.max(1, count - 1));
    return { observationId, pose: samples[observationId].pose };
  });
}

const rad = Math.PI / 180;
const headingDegrees = (yaw) => ((Math.round(yaw / rad) + 540) % 360) - 180;
const runId = () => crypto.randomUUID?.() ?? Array.from(crypto.getRandomValues(new Uint8Array(16)), (value) => value.toString(16).padStart(2, '0')).join('');
const palette = { route: '#70e2c2', observed: '#315f59', visible: '#4f9586' };
const defaultAlgorithmSummary = 'Next best view · 12 steps · Each new depth image and measured gain guide the next move.';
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
    const endpoint = this.endpoint ? new URL(this.endpoint, location.href) : new URL('http://127.0.0.1:8000/api/flight/v1/');
    if (this.endpoint) {
      const address = byId('bridgeEndpoint');
      address.querySelector('code').textContent = endpoint.href;
      address.hidden = false;
      byId('serverExample').hidden = true;
    }
    const python = navigator.platform.startsWith('Win') ? 'py -3.11' : 'python3';
    for (const example of byId('controllerExample').querySelectorAll('textarea')) {
      if (example.hasAttribute('data-flight-example')) {
        const policy = example.dataset.policy ? ` --policy ${example.dataset.policy}` : '';
        const mapping = example.id === 'mappingCommand' ? ' --map-every 3' : '';
        example.value = `${python} examples/spatial-strategy.py --url "${endpoint.origin}" --steps 6${policy}${mapping}`;
      } else example.value = `${python} serve_workbench.py --port 8000`;
      example.addEventListener('focus', () => example.select());
    }
    for (const button of byId('controllerExample').querySelectorAll('[data-copy]')) {
      button.addEventListener('click', async () => {
        const field = byId(button.dataset.copy);
        try {
          await navigator.clipboard.writeText(field.value);
          button.textContent = 'Copied';
        } catch {
          field.focus();
          field.select();
          button.textContent = 'Selected';
        }
        setTimeout(() => { button.textContent = 'Copy'; }, 1800);
      });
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
    byId('policyRecipe').value = JSON.stringify(DEFAULT_RECIPE, null, 2);
    byId('stepAlgorithm').addEventListener('click', () => this.startExample(null, true));
    byId('previewAlgorithm').addEventListener('click', () => this.previewExample());
    byId('runPolicyRecipe').addEventListener('click', () => {
      const status = byId('policyOutput');
      try {
        const recipe = parseWaypointRecipe(byId('policyRecipe').value);
        status.removeAttribute('data-error');
        status.textContent = 'Validated recipe. Starting a fresh flight…';
        this.startExample(recipe);
      } catch (error) {
        status.textContent = error instanceof SyntaxError ? 'The recipe is not valid JSON.' : error.message;
        status.dataset.error = '';
      }
    });
    byId('spatialDemo').addEventListener('click', () => this.demo());
    byId('spatialReset').addEventListener('click', () => this.reset());
    byId('spatialLoad').addEventListener('change', (event) => this.load(event.target));
    byId('openReplay').addEventListener('click', () => byId('spatialLoad').click());
    byId('gimbalToggle').addEventListener('click', () => this.toggleGimbal());
    for (const id of ['previewExposure', 'splatExposure']) {
      byId(id).addEventListener('click', () => {
        this.setPreviewExposure(!this.previewExposure);
        if (this.flight) this.onFrame?.(this.reconstructionFrame());
      });
    }
    byId('showExternalSetup').addEventListener('click', () => this.toggleExternalSetup());
    byId('runExampleAlgorithm').addEventListener('click', () => {
      if (this.exampleRun) {
        this.exampleRun.controller.abort();
        this.setExampleSummary('Stopping the example. An accepted viewpoint can still finish.');
      } else {
        this.startExample();
      }
    });
    byId('connectAlgorithm').addEventListener('click', () => {
      if (this.connection) this.detach();
      else this.connectExternalProgram();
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
    byId('showExternalSetup').disabled = loading;
    if (loading) {
      byId('externalSetup').hidden = true;
      byId('showExternalSetup').setAttribute('aria-expanded', 'false');
      this.releaseInputs();
      if (this.exampleRun) this.exampleSummary = null;
      this.cancelExample();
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
      this.world = createFlightWorld(layout, geometry.transform, geometry.bounds, geometry.vertices, {
        support: mesh?.navigation.support,
        requireCeiling: mesh?.enclosedFlightDomain,
      });
      this.layout = layout;
      this.mesh = mesh;
      this.setPreviewExposure(mesh?.enclosedFlightDomain === true);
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
    this.cancelExample();
    this.detach();
    this.releaseInputs();
    this.stop();
    this.ownedViews?.dispose();
    this.ownedViews = this.views = this.flight = null;
    this.world = null;
    this.reconstructions = [];
    this.setPreviewExposure(false);
    this.showControls(false);
  }

  setPreviewExposure(enabled) {
    this.previewExposure = enabled;
    byId('previewExposure').setAttribute('aria-pressed', String(enabled));
    byId('splatExposure').setAttribute('aria-pressed', String(enabled));
    for (const canvas of [this.canvases.camera, this.canvases.observed, this.canvases.overview]) {
      canvas.classList.toggle('lift-exposure', enabled);
    }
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
    byId('flightMetrics').hidden = !active;
    byId('spatialControls').hidden = !active || this.controlMode !== 'manual';
    byId('externalControls').hidden = !active || this.controlMode !== 'external';
    byId('gimbalToggle').hidden = byId('spatialReset').hidden = byId('openReplay').hidden = !active;
    byId('previewExposure').hidden = byId('splatExposure').hidden = !active;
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
    this.cancelExample();
    this.detach();
    const world = this.gimbal ? this.world : this.levelStartWorld;
    this.flight = new SpatialFlight(world, this.metadata, runId());
    this.reconstructions = [];
    this.observationId = -1;
    this.planner = new OnlineNBV();
    this.metrics = new ObservationMetrics();
    this.flight.metrics = this.metrics.rows;
    this.lastCommand = null;
    this.algorithmArrivals = 0;
    byId('nbvProgress').hidden = true;
    this.exampleSummary = null;
    this.nextWaypoint = null;
    byId('waypointStatus').hidden = true;
    byId('policyOutput').textContent = 'Edit the moves or run the example as written.';
    this.reviewTime = null;
    this.readOnly = false;
    this.samples = [];
    this.cachedSampleCount = -1;
    this.capture();
    this.showControls(true);
    const note = byId('scene-note');
    note.removeAttribute('data-error');
    note.textContent = this.controlMode === 'manual' ? 'Fly from the Drone camera in window 3.' : `Choose an algorithm to fly ${this.layout.name}.`;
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
    this.captureRGB();
    this.connection = connection;
    connection.poller = window.setInterval(() => this.sync(), 450);
    this.updateConnection();
    this.sync();
  }

  detach(beacon = false) {
    const { connection } = this;
    if (!connection) return;
    this.exampleRun?.controller.abort();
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
    if (this.controlMode !== 'external') return;
    const bridgeReady = Boolean(this.endpoint);
    const busy = !this.live || Boolean(this.flight?.segment);
    const attached = this.connection?.strategy?.status === 'connected';
    byId('showExternalSetup').disabled = !this.flight || Boolean(this.loadingScene);
    byId('gimbalToggle').disabled = busy || attached || Boolean(this.exampleRun);
    const button = byId('connectAlgorithm');
    button.hidden = !bridgeReady;
    button.textContent = this.connection ? 'Close bridge' : 'Enable bridge';
    button.disabled = Boolean(this.exampleRun) || (!this.connection && busy);
    const available = bridgeReady && this.flight && !this.loadingScene && !this.readOnly && !this.flight.segment && !attached;
    const example = byId('runExampleAlgorithm');
    example.textContent = this.exampleRun ? 'Stop NBV' : 'Run NBV';
    example.disabled = this.exampleRun ? this.exampleRun.controller.signal.aborted : !available;
    byId('stepAlgorithm').disabled = byId('previewAlgorithm').disabled = !available || Boolean(this.exampleRun) || !this.live;
    byId('runPolicyRecipe').disabled = !available || Boolean(this.exampleRun);
    byId('play').disabled = Boolean(this.exampleRun || this.flight?.segment || attached) || !this.flight?.segments.length;
    const status = byId('spatialApi');
    const message = this.loadingScene ? 'Loading scene' : this.readOnly ? 'Replay file'
      : this.exampleRun && !attached && !this.connection?.error ? 'Planning flight'
      : this.exampleSummary?.heading ?? this.connection?.state
      ?? (bridgeReady ? 'Ready for an algorithm' : 'Open the local workbench to run live algorithms');
    if (status.textContent !== message) status.textContent = message;
    status.toggleAttribute('data-error', Boolean(this.exampleSummary?.error || this.connection?.error));
    const next = byId('externalNextStep');
    const instruction = !bridgeReady ? 'Start the local server and open its URL.'
      : this.exampleRun ? 'Stop this run before starting your program.'
      : !this.live ? 'Return to live or reset the flight to connect.'
      : attached ? 'Your program controls the drone.'
      : !this.connection ? 'Enable the bridge to accept commands.'
      : 'Run one command from the repository root. Keep this tab open.';
    if (next.textContent !== instruction) next.textContent = instruction;
    this.updateAlgorithmSummary();
  }

  toggleExternalSetup() {
    if (this.loadingScene || !this.flight) return;
    const panel = byId('externalSetup');
    panel.hidden = !panel.hidden;
    byId('showExternalSetup').setAttribute('aria-expanded', String(!panel.hidden));
    if (!panel.hidden && !this.exampleRun) this.connectExternalProgram();
    else this.updateConnection();
  }

  connectExternalProgram() {
    this.exampleSummary = null;
    try {
      this.connect();
    } catch (error) {
      this.setExampleSummary(`Could not start the connection. ${error.message}`, { error: true });
    }
    this.updateConnection();
  }

  cancelExample() {
    this.exampleRun?.controller.abort();
    this.exampleRun = null;
  }

  setExampleSummary(message, { error = false, practice = false, heading } = {}) {
    this.exampleSummary = { message, error, practice, heading };
    this.updateConnection();
  }

  updateAlgorithmSummary() {
    const arrivals = this.algorithmArrivals;
    const replay = arrivals ? `${arrivals} recorded viewpoint${arrivals === 1 ? '' : 's'}. Review on the timeline or export the replay.` : '';
    const last = this.lastCommand;
    const strategy = this.connection?.strategy;
    let message = defaultAlgorithmSummary;
    let isError = false;
    if (this.loadingScene) {
      message = 'Preparing the next flight…';
    } else if (this.readOnly) {
      message = 'Use Play replay to review this flight or Reset to start a new one.';
    } else if (!this.endpoint) {
      message = 'Open Connect your algorithm for the launch command.';
    } else if (this.exampleSummary) {
      ({ message, error: isError } = this.exampleSummary);
    } else if (this.connection?.error) {
      message = 'Check that this tab is open on the local SmartDroneScan server and no other tab controls the flight.';
    } else if (strategy?.status === 'connected' && !this.connection.receivedCommand) {
      message = 'Waiting for the first viewpoint. Have your connected program send a command.';
    } else if (strategy?.status === 'connected' && last?.status === 'accepted') {
      message = `Received viewpoint ${arrivals + 1}. The drone is moving to it.`;
    } else if (strategy?.status === 'connected' && last?.status === 'rejected') {
      message = `Viewpoint rejected. ${last.reason}`;
      isError = true;
    } else if (strategy?.status === 'connected') {
      message = `Reached viewpoint ${arrivals}. Stop the running program to replay this flight.`;
    } else if (strategy?.status === 'disconnected' && this.connection.externalPolicy) {
      const steps = this.connection.externalPolicy.steps;
      message = steps ? `${steps} step${steps === 1 ? '' : 's'} recorded. Play replay or connect another program.`
        : 'No steps recorded. Connect another program to continue.';
    } else if (this.connection && !byId('externalSetup').hidden) {
      message = 'Send XYZ and body yaw. Omitted camera angles hold their value. Gimbal off locks both to zero.';
    } else if (replay) {
      message = replay;
    } else if (strategy?.status === 'disconnected') {
      message = 'Ready for another policy or an NBV run.';
    } else if (this.connection && !this.connection.claim) {
      message = 'Open Connect your algorithm for the Python commands.';
    } else if (!this.live) {
      message = 'Return to live from the timeline to run another algorithm.';
    }
    const status = byId('algorithmSummary');
    if (status.textContent !== message) status.textContent = message;
    status.toggleAttribute('data-error', isError);
    byId('examplePracticeScene').hidden = !this.exampleSummary?.practice || this.metadata?.source === 'Bundled GLB sample';
  }

  showWaypoint(target, ordinal) {
    this.nextWaypoint = target ? { target, ordinal } : null;
    const status = byId('waypointStatus');
    status.textContent = target ? `Waypoint ${ordinal} · XYZ ${stringifyPosition(target.position)} m` : '';
    status.hidden = !target;
    this.draw();
  }

  previewExample() {
    if (!this.live || this.flight.segment) return;
    const state = { ...this.observation, gimbalEnabled: this.gimbal };
    const candidates = this.planner.rank(state);
    const choice = candidates.find(({ target }) => !this.flight.plan(this.gimbalPose(target)).reason);
    if (!choice) {
      this.setExampleSummary('No safe waypoint from this position. Reset the flight to plan from the launch point.', { error: true });
      return;
    }
    this.showWaypoint(choice.target, this.algorithmArrivals + 1);
    this.setExampleSummary(`${candidates.length} positions evaluated · ${choice.gain} unknown cells in the selected view · Step to fly`);
  }

  async startExample(recipe = null, single = false) {
    if (!this.endpoint || !this.flight || this.readOnly || this.loadingScene || this.exampleRun || this.flight.segment
      || this.connection?.strategy?.status === 'connected') return;
    if (!this.live || (recipe && this.flight.segments.length) || (!single && this.algorithmArrivals >= EXAMPLE_VIEWPOINTS)) this.reset();
    const offset = recipe ? 0 : this.algorithmArrivals;
    const task = { flight: this.flight, controller: new AbortController() };
    this.exampleRun = task;
    byId('nbvProgress').hidden = Boolean(recipe) || offset >= EXAMPLE_VIEWPOINTS;
    byId('nbvProgress').value = offset;
    const current = () => this.exampleRun === task && this.flight === task.flight;
    const name = recipe ? RECIPE_NAME : EXAMPLE_NAME;
    const total = recipe?.length ?? (single ? offset + 1 : EXAMPLE_VIEWPOINTS);
    this.setExampleSummary(`Starting ${name} on ${this.layout.name}…`);
    this.draw();
    try {
      this.connect();
      const { moved, steps } = await runExampleAlgorithm({
        endpoint: this.endpoint, runId: task.flight.runId, signal: task.controller.signal,
        recipe, planner: this.planner, steps: total - offset, offset,
        validate: (target) => this.flight.plan(this.gimbalPose(target)).reason,
        preview: (target, turn, gain, count) => {
          if (!current()) return;
          this.setExampleSummary(recipe ? `Recipe move ${turn} of ${total}` : `${count} positions · predicted gain ${gain} unknown cells`);
          this.showWaypoint(target, turn);
        },
        checkConnection: () => {
          if (this.connection?.error) throw new Error(this.connection.state);
        },
        progress: ({ status, turn, reason }) => {
          if (!current() || task.controller.signal.aborted) return;
          const label = `Viewpoint ${turn} of ${total}`;
          const messages = {
            connected: `${name} connected. Choosing the first viewpoint…`,
            received: `${label} received by the flight API.`,
            arrived: `${label} reached.`,
            retry: `${label} rejected. ${reason} Trying another viewpoint.`,
          };
          this.setExampleSummary(messages[status], { error: status === 'retry' });
          if (recipe) byId('policyOutput').textContent = messages[status];
        },
      });
      if (!current()) return;
      const count = `${steps + offset} viewpoint${steps + offset === 1 ? '' : 's'}`;
      const message = single
        ? `Viewpoint ${offset + 1} recorded. ${moved ? 'Step again or continue with Run NBV.' : 'Scanned from the current position.'}`
        : moved ? `${count} recorded. Review on the timeline or export the replay.`
        : `${count} recorded at a fixed position. No safe translation was found in this scene.`;
      this.setExampleSummary(message, { heading: single ? 'Step complete' : 'Run complete', practice: !single && !moved });
      if (recipe) byId('policyOutput').textContent = message;
    } catch (error) {
      if (!current()) return;
      const stopped = task.controller.signal.aborted;
      const replayHint = this.algorithmArrivals ? ' Recorded viewpoints are available to replay.' : '';
      this.setExampleSummary(stopped ? replayHint.trim() || 'The example stopped sending viewpoints.' : `${error.message}${replayHint}`, {
        heading: stopped ? 'Run stopped' : 'Run could not finish',
        error: !stopped,
        practice: !stopped && !this.connection?.error && error.status !== 409,
      });
      if (recipe) byId('policyOutput').textContent = this.exampleSummary.message;
    } finally {
      if (current()) {
        this.exampleRun = null;
        this.showWaypoint(null);
      }
    }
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
    const sensor = this.views.captureSpatial(pose, { pixels: true, encode: Boolean(this.connection) });
    this.samples.push({ timeSeconds, points, pose, surface: this.surfaceFromPixels(pose, sensor.pixels) });
    this.observationId += 1;
    this.observation = {
      schema: FLIGHT_SCHEMA, runId: flight.runId, scene: flight.scene, observationId: this.observationId, timeSeconds, pose,
      metrics: this.metrics.record(pose, timeSeconds, points),
      camera: { ...cameraBasis(pose), intrinsics: cameraIntrinsics(), depth, rgbDataUrl: sensor.rgbDataUrl },
    };
    if (this.controlMode === 'external') this.planner.observe(this.observation);
    if (this.connection) this.captureRGB();
    this.dirty = true;
    this.replayDirty = true;
  }

  captureRGB() {
    const { camera, pose } = this.observation;
    camera.rgbDataUrl ??= this.views.captureSpatial(pose).rgbDataUrl;
    camera.mappingDepth ??= sampleDepth(this.world.index, pose, 96, 54).depth;
  }

  surfaceFromPixels(pose, pixels) {
    const { depth } = sampleDepth(this.world.index, pose, 32, 18);
    return rgbdSurface(pose, depth, pixels);
  }

  async trainingFrames(time, signal, progress) {
    const flight = this.flight;
    const samples = trainingSamples(this.samples, time);
    if (samples.length < 2) throw new Error('Fly to another viewpoint before fitting.');
    const frames = [];
    try {
      for (const { observationId, pose } of samples) {
        progress(frames.length + 1, samples.length);
        await new Promise(requestAnimationFrame);
        signal.throwIfAborted();
        if (this.flight !== flight) throw new Error('Flight changed.');
        const { depth } = sampleDepth(this.world.index, pose, 96, 54);
        const { rgbDataUrl } = this.views.captureSpatial(pose);
        frames.push({ observationId, camera: { ...cameraBasis(pose), intrinsics: cameraIntrinsics(), depth, rgbDataUrl } });
      }
      return frames;
    } finally {
      // The offscreen sensor shares the scene camera. Restore the current live or replay pose.
      if (this.flight === flight) this.draw();
    }
  }

  reconstructionFrame() {
    return {
      flight: this.flight, secondViewTime: this.samples[1]?.timeSeconds,
      enclosed: Boolean(this.mesh?.enclosedFlightDomain), exposure: this.previewExposure,
      runId: this.flight.runId, time: this.displayed.time, reconstructions: this.reconstructions,
      rgbdFaces: this.rgbd?.faces ?? 0, rgbdFrames: Math.max(0, this.cachedSampleCount),
    };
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
      const data = await response.json().catch(() => null);
      if (!response.ok || !data) {
        throw new Error(data?.error || 'No flight API responded at this address. Open the local SmartDroneScan server.');
      }
      return data;
    })();
    connection.request = request;
    try {
      const data = await request;
      if (this.connection !== connection || this.flight !== flight || this.controlMode !== 'external') return;
      connection.claim = connection.error = false;
      const { strategy } = data;
      if (strategy?.status === 'connected' && strategy.id !== connection.strategy?.id) {
        connection.receivedCommand = false;
        connection.externalPolicy = this.exampleRun ? null : { id: strategy.id, steps: 0 };
        if (!this.exampleRun) {
          this.exampleSummary = null;
          byId('nbvProgress').hidden = true;
        }
      }
      connection.strategy = strategy;
      if (strategy?.id !== connection.externalPolicy?.id) connection.externalPolicy = null;
      connection.state = strategy?.status === 'connected'
        ? `Algorithm connected · ${strategy.name || 'External strategy'}`
        : connection.externalPolicy ? `Last policy · ${strategy.name}` : 'Waiting for your program';
      if (data.command && data.command.commandId !== this.lastCommand?.commandId) {
        connection.receivedCommand = true;
        const { command } = data;
        const stale = command.observationId !== this.observationId || command.runId !== flight.runId;
        const accepted = this.start(stale ? null : this.gimbalPose(command), command.commandId);
        if (accepted && connection.externalPolicy) connection.externalPolicy.pending = command.commandId;
      }
      if (Array.isArray(data.reconstructions)) {
        this.reconstructions = data.reconstructions;
        this.onFrame?.(this.reconstructionFrame());
      }
    } catch (error) {
      if (this.connection === connection) {
        connection.state = error.name === 'TimeoutError' || error instanceof TypeError
          ? 'Could not reach the local flight API. Check the server address and port.'
          : error.message;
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
    if (!this.live || this.flight.segment || this.exampleRun || this.connection?.strategy?.status === 'connected') return;
    // Before the first command the camera configuration defines observation zero.
    // A fresh run also invalidates commands targeting the old initial image.
    if (!this.flight.segments.length && !this.flight.commandHistory.length) {
      const reconnect = Boolean(this.connection);
      this.gimbal = !this.gimbal;
      this.reset();
      if (reconnect) this.connect();
      return;
    }
    const { pose } = this.flight;
    if (this.gimbal && (pose.cameraYaw || pose.cameraPitch)
        && !this.start({ ...pose, cameraYaw: 0, cameraPitch: 0 })) return;
    this.gimbal = !this.gimbal;
    if (this.nextWaypoint) {
      this.nextWaypoint = null;
      this.exampleSummary = null;
      byId('waypointStatus').hidden = true;
    }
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
        if (model) {
          this.lastCommand = { commandId, status: 'arrived' };
          this.algorithmArrivals += 1;
          const policy = this.connection?.externalPolicy;
          if (policy?.pending === commandId) policy.steps += 1;
        }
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
    if (!this.flight || this.flight.segment || this.exampleRun) return;
    this.releaseInputs();
    this.dirty = true;
    this.replayPlaying = false;
    const end = this.flight.timeSeconds;
    // The native range input can round its numeric maximum when serializing the value.
    this.reviewTime = time >= end - 1e-9 ? end : Math.max(0, time);
    this.draw();
  }

  jump(direction) {
    if (!this.flight || this.exampleRun) return;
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
    if (!this.flight || this.flight.segment || !this.flight.segments.length || this.exampleRun) return;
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
    if (!file || !this.flight || this.flight.segment || this.exampleRun) return;
    if (file.size > 1024 * 1024) {
      this.status('Choose a spatial flight replay below 1 MiB.', true);
      return;
    }
    const active = this.flight;
    try {
      const data = JSON.parse(await file.text());
      if (this.flight !== active || this.flight.segment || this.exampleRun) return;
      const initial = data?.initialPose;
      const world = initial?.cameraYaw === 0 && initial.cameraPitch === 0 ? this.levelStartWorld : this.world;
      const replay = restoreReplay(data, world, this.metadata);
      this.detach();
      this.releaseInputs();
      this.stop();
      this.flight = replay;
      byId('nbvProgress').hidden = true;
      this.metrics = new ObservationMetrics();
      replay.metrics = this.metrics.rows;
      this.algorithmArrivals = replay.commandHistory.filter(({ source, status }) => source === 'model' && status === 'arrived').length;
      this.exampleSummary = null;
      this.nextWaypoint = null;
      byId('waypointStatus').hidden = true;
      byId('policyOutput').textContent = 'Edit the moves or run the example as written.';
      this.reconstructions = [];
      this.readOnly = true;
      this.reviewTime = 0;
      this.samples = [{ timeSeconds: 0, pose: replay.start }];
      for (const segment of replay.segments) this.samples.push({ timeSeconds: segment.end, pose: segment.to });
      this.cachedSampleCount = -1;
      this.status('Replay loaded. Play or drag the timeline.');
      this.draw();
    } catch (error) {
      this.status(error.message, true);
    }
  }

  recordThrough(sampleCount) {
    while (this.metrics.rows.length < sampleCount) {
      const sample = this.samples[this.metrics.rows.length];
      sample.points ??= sampleDepth(this.world.index, sample.pose).points;
      this.metrics.record(sample.pose, sample.timeSeconds, sample.points);
    }
  }

  exportReplay() {
    // Imported replays evaluate displayed frames lazily. Export every row even at t=0.
    this.recordThrough(this.samples.length);
    return this.flight.replay();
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
      this.recordThrough(sampleCount);
      this.rgbd = combineRgbdSurfaces(this.samples.slice(0, sampleCount).map((sample) => {
        sample.surface ??= this.surfaceFromPixels(sample.pose, this.views.captureSpatial(sample.pose, { pixels: true, encode: false }).pixels);
        return sample.surface;
      }));
      const support = this.mesh?.navigation.support;
      this.mapHits = [...new Map(this.points.map((position) => {
        const projected = gridFromWorld(this.transform, position);
        const x = Math.floor(projected.x);
        const y = Math.floor(projected.y);
        return [y * this.layout.width + x, { x, y }];
      })).values()].filter(({ x, y }) => x >= 0 && y >= 0 && x < this.layout.width && y < this.layout.height
        && (!support || support[y * this.layout.width + x]));
    }
    const head = this.projectedPose;
    const track = [flight.start.position, ...flight.segments.filter(({ end }) => end <= time + 1e-6).map(({ to }) => to.position)];
    const gridCenter = (position) => {
      const { x, y } = gridFromWorld(this.transform, position);
      return { x: x - .5, y: y - .5 };
    };
    const target = segment && time < segment.end ? segment.to.position : this.live ? this.nextWaypoint?.target.position : null;
    const trail = track.map((position) => ({ position: gridCenter(position) }));
    const frame = { step: trail.length - 1, observed: this.mapHits, visible: [], waypoint: target && gridCenter(target), path: target ? [head, gridCenter(target)] : [] };
    drawFlightMap(this.map, { scene: this.layout, frames: trail, spatial: true, support: this.mesh?.navigation.support }, frame, head, this.mapView, palette);
    this.onFrame?.(this.reconstructionFrame());
    const observations = byId('showObservations').checked;
    this.canvases.observed.dataset.layer = observations ? 'depth' : 'surface';
    this.views.drawSpatial(pose, track, this.points, this.targetMarker.checked ? target : null,
      this.canvases, this.observedView, this.overviewView, this.cutaway.checked, this.rgbd, observations);

    const reading = this.metrics.rows[sampleCount - 1];
    byId('nbvProgress').value = this.reviewTime === null ? this.algorithmArrivals : Math.min(reading.observationId, this.algorithmArrivals);
    byId('metricStep').textContent = reading.observationId;
    byId('metricDistance').textContent = reading.distanceM.toFixed(2) + ' m';
    byId('metricNew').textContent = '+' + reading.newVoxels;
    byId('metricSeen').textContent = reading.observedVoxels;
    byId('metricDepth').textContent = reading.depthHits + '/144';
    byId('metricHeight').textContent = pose.position.y.toFixed(2) + ' m';
    const yaw = headingDegrees(pose.bodyYaw + pose.cameraYaw);
    const bodyYaw = headingDegrees(pose.bodyYaw);
    const pitch = Math.round(pose.cameraPitch / rad);
    byId('cameraHeading').textContent = `Body ${bodyYaw}° · camera yaw ${yaw}° · pitch ${pitch}°`;
    byId('selectedTask').textContent = this.layout.name;
    byId('phase').textContent = this.loadingScene ? 'Loading' : flight.segment ? 'In flight' : !this.live ? 'Replay' : 'Live';
    byId('frameTime').textContent = `XYZ ${stringifyPosition(pose.position)} m${this.live ? '' : ' · replay'}`;
    byId('viewerInfo').textContent = observations
      ? `${sampleCount} viewpoint${sampleCount === 1 ? '' : 's'} · ${this.points.length.toLocaleString('en')} depth samples`
      : `RGB-D surface · ${sampleCount} viewpoint${sampleCount === 1 ? '' : 's'} · ${this.rgbd.faces.toLocaleString('en')} surface patches`;
    if (!observations && sampleCount === 1 && this.endpoint) {
      const action = !this.live ? 'Advance replay' : this.controlMode === 'external' ? 'Click Step' : 'Fly one step';
      byId('viewerInfo').textContent += ` · ${action} to fit 3DGS`;
    }
    byId('sceneInfo').textContent = 'Source geometry and 3D flight path · drag to orbit';
    delete this.canvases.camera.dataset.step;
    this.canvases.camera.dataset.position = stringifyPosition(pose.position);
    this.canvases.camera.dataset.heading = String(yaw);
    this.canvases.camera.dataset.bodyYaw = String(bodyYaw);
    this.canvases.camera.dataset.pitch = String(pitch);
    this.canvases.camera.setAttribute('aria-label', `Drone camera at XYZ ${stringifyPosition(pose.position)} meters`);
    this.canvases.overview.setAttribute('aria-label', `${this.layout.name} geometry, drone, and 3D route`);
    this.canvases.observed.dataset.rgbdFaces = String(this.rgbd.faces);
    this.canvases.observed.dataset.rgbdFrames = String(sampleCount);
    this.canvases.observed.setAttribute('aria-label', observations
      ? `${this.points.length} observed depth samples in 3D` : `RGB-D surface with ${this.rgbd.faces} patches from ${sampleCount} viewpoints`);
    const scrubber = byId('scrubber');
    scrubber.step = 'any';
    const maxTime = flight.segment?.end ?? flight.timeSeconds;
    scrubber.max = maxTime;
    scrubber.value = time;
    scrubber.setAttribute('aria-valuetext', `${time.toFixed(2)} seconds of ${maxTime.toFixed(2)}`);
    const timelineLocked = Boolean(flight.segment || this.exampleRun);
    scrubber.disabled = byId('play').disabled = timelineLocked || !flight.segments.length;
    byId('previous').disabled = timelineLocked || time <= 0;
    byId('next').disabled = timelineLocked || time >= maxTime - 1e-5;
    byId('latest').disabled = timelineLocked || (!this.readOnly && this.reviewTime === null) || (this.readOnly && time >= maxTime);
    byId('latest').textContent = this.readOnly ? 'Last frame' : 'Return to live';
    byId('clock').textContent = `${time.toFixed(2)} / ${maxTime.toFixed(2)} s`;
    byId('play').textContent = this.replayPlaying ? 'Pause replay' : 'Play replay';
    byId('export').disabled = !flight.segments.length;
    const piloting = this.canPilot;
    byId('spatialDemo').disabled = Boolean(flight.segment) || !piloting;
    byId('spatialKeyboard').disabled = !piloting;
    byId('spatialLoad').disabled = byId('openReplay').disabled = Boolean(timelineLocked || this.loadingScene);
    byId('spatialReset').disabled = Boolean(this.loadingScene);
    const gimbal = byId('gimbalToggle');
    const label = this.gimbal ? 'Gimbal on' : 'Gimbal off';
    if (gimbal.textContent !== label) gimbal.textContent = label;
    gimbal.setAttribute('aria-pressed', String(this.gimbal));
    gimbal.disabled = !this.live || timelineLocked;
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
  }
}
