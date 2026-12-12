import { SCENES, VIEW_POLICIES, ROUTE_PLANNERS, simulate } from "./simulator.mjs";
import { canvasSurface, dot, drawCamera, drawFlightMap, drawOrbit, line } from "./view-renderers.mjs";
import { SpatialWorkbench } from "./spatial-workbench.mjs";

const byId = (id) => document.getElementById(id);
const scene = byId("scene");
const modeButtons = [...document.querySelectorAll("[data-flight-mode]")];
const budget = byId("budget");
const scrubber = byId("scrubber");
const play = byId("play");
const previous = byId("previous");
const next = byId("next");
const speed = byId("speed");
const chart = byId("coverage-chart");
const map = byId("map");
const camera = byId("cameraViewer");
const observed = byId("observedView");
const reconstructionCanvas = byId("reconstructionView");
const overview = byId("sceneViewer");
const targetMarker = byId("cameraCandidates");
const sceneFile = byId("sceneFile");
const navigationFile = byId("navigationFile");
const upAxis = byId("sceneUpAxis");
const importStatus = byId("sceneImportStatus");
const sampleButton = byId("sample-scene");
const clearScene = byId("clear-scene");
const cutaway = byId("sceneCutaway");
const importedId = "local-model";
const catalogEndpoint = document.querySelector('meta[name="smartdronescan-scene-library"]')?.content || "";
const meshCanvases = { camera, observed, overview };
const number = new Intl.NumberFormat("en");
const percent = new Intl.NumberFormat("en", { style: "percent", maximumFractionDigits: 1 });
const reducedMotion = matchMedia("(prefers-reduced-motion: reduce)");
const lanes = [
  { id: "a", label: "Strategy A", view: "nearest", route: "astar", palette: { route: "#70e2c2", observed: "#315f59", visible: "#4f9586" } },
  { id: "b", label: "Strategy B", view: "gain", route: "astar", palette: { route: "#ffd086", observed: "#69553a", visible: "#9a7346" } },
];
const mapView = { zoom: 1, follow: false, center: null, panX: 0, panY: 0 };
const viewDefaults = { angle: -.56, zoom: 1.14, center: null };
const observedView = { ...viewDefaults, follow: false };
const overviewView = { ...viewDefaults, follow: false };
const reconstructionDefaults = { ...viewDefaults, zoom: 1, pitch: .29 };
const reconstructionOrbit = { ...reconstructionDefaults };
const reconstructionCutaway = byId("reconstructionCutaway");
const initialMode = new URLSearchParams(location.search).get("mode");
const served = Boolean(document.querySelector('meta[name="smartdronescan-flight-api"]').content);
let mode = ["spatial", "external", "grid"].includes(initialMode) ? initialMode : served ? "external" : "spatial";
const viewGrid = byId("fourViews");
viewGrid.prepend(camera.closest(".viewpanel"), observed.closest(".viewpanel"));
const spatial = new SpatialWorkbench({
  canvases: meshCanvases, map, mapView, observedView, overviewView, targetMarker, cutaway, onFrame: updateReconstruction,
});
const states = { complete: "Full coverage", budget: "Budget reached", stalled: "No useful viewpoint" };

let runs = [];
let active = 0;
let cursor = 0;
let lastMove = 0;
let progress = 0;
let runVersion = 0;
let lastReadout = "";
let playing = false;
let animation = null;
let stepStarted = null;
let lastPaint = 0;
let imported = null;
let candidateFile = null;
let importBusy = false;
let catalog = [];
let defaultDatasetId = null;
let savedBrowserFile = null;
let selectedScene = "studio";
let reconstructionFrame = null;
let importedReconstruction = null;
let activeReconstruction = null;
let reconstructionRenderer = null;
let reconstructionLoading = false;
let reconstructionCount = 0;
const fitButton = byId("fitGaussians");
const fitStatus = byId("fitStatus");
const saveFit = byId("saveFit");
const toggleFit = byId("toggleFit");
let fitting = null;
let fitted = null;
let visibleFit = null;
let fittedOverview = null;
let fitError = "";
let layer = "mapper";

function fitSummary({ report, timeSeconds }) {
  const { trainingViews, gaussians, initialLoss, finalLoss } = report;
  return `${trainingViews} views · ${number.format(gaussians)} splats · train RGB MSE ${initialLoss.toPrecision(3)} → ${finalLoss.toPrecision(3)} · at ${timeSeconds.toFixed(2)} s`;
}

function clearFit() {
  fitting?.abort();
  fitting = null;
  if (fitted) URL.revokeObjectURL(fitted.url);
  fitted = null;
  fittedOverview = null;
  reconstructionCutaway.checked = false;
  fitError = "";
  layer = "mapper";
}

function showFitControls() {
  const frame = reconstructionFrame;
  const ready = frame?.secondViewTime <= frame?.time;
  fitButton.hidden = mode === "grid";
  fitButton.disabled = !fitting && (!served || !ready || spatial.loadingScene);
  fitButton.textContent = fitting ? "Cancel fit" : "Fit 3DGS";
  fitButton.title = fitting ? "Stop waiting and discard this request"
    : !served ? "Start the local workbench server to fit Gaussians"
    : !ready ? "Fly one step or advance the replay to the second viewpoint"
    : "Train on up to 13 completed views through the displayed time";
  const showing = activeReconstruction?.fit && !byId("showObservations").checked;
  toggleFit.hidden = saveFit.hidden = !visibleFit;
  toggleFit.textContent = showing ? "Show RGB-D" : "Show 3DGS";
  if (visibleFit) saveFit.href = visibleFit.url;
  else saveFit.removeAttribute("href");
  const message = fitting?.message || fitError || (visibleFit ? fitSummary(visibleFit) : "");
  byId("fitInfo").hidden = mode === "grid" || !message;
  if (fitStatus.textContent !== message) fitStatus.textContent = message;
  fitStatus.toggleAttribute("data-error", Boolean(fitError));
}

fitButton.addEventListener("click", async () => {
  if (fitting) {
    fitting.abort();
    fitting = null;
    showFitControls();
    return;
  }
  const job = new AbortController();
  const { signal } = job;
  fitting = job;
  fitError = "";
  job.time = reconstructionFrame.time;
  const timer = setTimeout(() => job.abort(new Error("3DGS timed out after 2 minutes. Try again.")), 120000);
  try {
    const frames = await spatial.trainingFrames(job.time, signal, (i, n) => {
      job.message = `Capturing RGB-D view ${i}/${n}…`;
      showFitControls();
    });
    signal.throwIfAborted();
    job.message = `Fitting 3DGS on ${frames.length} views…`;
    showFitControls();
    const response = await fetch("/api/flight/v1/fit-gaussians", {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ frames }), signal,
    });
    const data = await response.json().catch(() => null);
    signal.throwIfAborted();
    if (!response.ok) throw new Error(data?.error || `Local 3DGS service unavailable (HTTP ${response.status}). Check the server and fitting dependencies.`);
    const { report, plyBase64 } = data ?? {};
    if (!plyBase64 || !report?.gaussians || ![report.initialLoss, report.finalLoss].every(Number.isFinite)) {
      throw new Error("The 3DGS service returned an incomplete result.");
    }
    const bytes = Uint8Array.from(atob(plyBase64), c => c.charCodeAt(0));
    const file = new Blob([bytes], { type: "application/octet-stream" });
    const { forward } = frames[0].camera;
    const url = URL.createObjectURL(file);
    if (fitted) URL.revokeObjectURL(fitted.url);
    fitted = {
      id: url, url, file, timeSeconds: job.time, upAxis: "Y", label: "3DGS",
      report: { trainingViews: frames.length, ...report }, forward,
    };
    layer = "fit";
    byId("showObservations").checked = false;
    updateReconstruction(reconstructionFrame);
    render();
  } catch (error) {
    if (job === fitting) fitError = signal.reason?.message || error.message;
  } finally {
    clearTimeout(timer);
    if (job === fitting) fitting = null;
    showFitControls();
  }
});

toggleFit.addEventListener("click", () => {
  const observation = byId("showObservations");
  layer = activeReconstruction?.fit && !observation.checked ? "rgbd" : "fit";
  observation.checked = false;
  updateReconstruction(reconstructionFrame);
  showReconstruction();
  render();
});

function showReconstruction() {
  showFitControls();
  const observation = byId("showObservations").checked;
  const loaded = Boolean(reconstructionCount && !reconstructionLoading);
  const rgbd = mode !== "grid" && Boolean(reconstructionFrame?.rgbdFaces) && !loaded;
  observed.hidden = !observation && !rgbd;
  for (const id of ["observationFollow", "splatDrone", "viewerInfo"]) byId(id).hidden = observed.hidden;
  reconstructionCanvas.hidden = observation || !loaded;
  byId("reconstructionCutawayControl").hidden = observation || !loaded;
  byId("reconstructionEmpty").hidden = observation || loaded || rgbd;
  byId("reconstructionEmpty").firstElementChild.textContent =
    reconstructionLoading ? "Loading Gaussian reconstruction…" : "Waiting for RGB-D observations";
  byId("reconstructionEmpty").lastElementChild.textContent = mode === "grid"
    ? "Open Free flight or Benchmark to view Gaussian reconstructions."
    : "Fly to a visible surface or open a Gaussian PLY from an external mapper.";
  byId("showMapper").hidden = byId("reconstructionTools").hidden = mode === "grid" || observation;
  byId("reconstructionStatus").hidden = mode === "grid" || observation;
  byId("clearReconstruction").hidden = !importedReconstruction;
  if (!reconstructionCanvas.hidden) reconstructionRenderer.draw({
    ...reconstructionOrbit, cutaway: reconstructionCutaway.checked,
    enclosed: reconstructionFrame.enclosed || activeReconstruction?.fit, exposure: reconstructionFrame.exposure,
  });
}

async function updateReconstruction(frame) {
  const surfaceChanged = Boolean(reconstructionFrame?.rgbdFaces) !== Boolean(frame?.rgbdFaces)
    || reconstructionFrame?.exposure !== frame?.exposure;
  if (reconstructionFrame?.flight !== frame?.flight) {
    clearFit();
    importedReconstruction = null;
  }
  if (fitting && frame.time < fitting.time) {
    fitting.abort();
    fitting = null;
  }
  reconstructionFrame = frame;
  const local = importedReconstruction?.timeSeconds <= frame?.time ? importedReconstruction : null;
  const published = frame?.reconstructions
    .filter(({ timeSeconds }) => timeSeconds <= frame.time)
    .sort((a, b) => b.timeSeconds - a.timeSeconds)[0];
  visibleFit = fitted?.timeSeconds <= frame?.time ? fitted : null;
  if (published?.report && (!visibleFit || published.timeSeconds > visibleFit.timeSeconds)
      && new URL(published.url, location.href).origin === location.origin) visibleFit = published;
  const candidate = layer === "rgbd" ? null : layer === "fit" && visibleFit ? visibleFit : local ?? published;
  const id = candidate && `${frame.runId}/${candidate.id}`;
  if (id === activeReconstruction?.id || (!candidate && !activeReconstruction)) {
    if (surfaceChanged) showReconstruction();
    else showFitControls();
    return;
  }
  const request = candidate ? { id, fit: candidate === visibleFit } : null;
  activeReconstruction = request;
  reconstructionCount = 0;
  const status = byId("reconstructionStatus");
  status.textContent = "";
  status.removeAttribute("data-error");
  if (!candidate) {
    reconstructionLoading = false;
    reconstructionRenderer?.clear();
    showReconstruction();
    return;
  }
  reconstructionLoading = true;
  showReconstruction();
  try {
    const { GaussianReconstructionView } = await import("./gaussian-reconstruction.mjs");
    if (request !== activeReconstruction) return;
    reconstructionRenderer ??= new GaussianReconstructionView(reconstructionCanvas);
    const source = candidate.file ?? new URL(candidate.url, location.href);
    if (source instanceof URL && source.origin !== location.origin) throw new Error("Use a reconstruction published by this workbench.");
    const { count } = await reconstructionRenderer.load(source, { upAxis: candidate.upAxis });
    if (request !== activeReconstruction) return;
    reconstructionCount = count;
    if (request.fit && !fittedOverview) {
      const { min, max } = reconstructionRenderer.model;
      const { forward } = candidate;
      // Match the source overview for room scans. Early fits often show just one wall.
      const angle = forward ? Math.atan2(-forward.x, -forward.z) - Math.PI / 7 : reconstructionDefaults.angle;
      const roomScan = candidate.report.trainingViews >= 3;
      fittedOverview = frame.enclosed
        ? { angle: max[0] - min[0] >= max[2] - min[2] ? 0 : Math.PI / 2, pitch: 1.05, zoom: 1.20 }
        : roomScan ? { angle: overviewView.angle, pitch: .79, zoom: 1.18 }
          : { angle, pitch: .62, zoom: 1.18 };
      reconstructionCutaway.checked = frame.enclosed || roomScan;
      Object.assign(reconstructionOrbit, reconstructionDefaults, fittedOverview);
    }
    const timestamp = `${candidate.file ? "assigned" : "captured"} at ${candidate.timeSeconds.toFixed(2)} s`;
    status.textContent = request.fit ? fitSummary(candidate)
      : `${candidate.file ? "Imported " : ""}${candidate.label} · ${count.toLocaleString("en")} Gaussians · ${timestamp}`;
  } catch (error) {
    if (request !== activeReconstruction) return;
    status.textContent = error.message;
    if (request.fit) fitError = error.message;
    status.dataset.error = "";
  } finally {
    if (request === activeReconstruction) {
      reconstructionLoading = false;
      showReconstruction();
    }
  }
}

function activeMesh() {
  return imported?.selection === selectedScene ? imported : null;
}

function populate(select, choices, value) {
  select.replaceChildren(...choices.map(({ id, name }) => new Option(name, id)));
  select.value = value;
}

function datasetSelection(id) {
  return "dataset:" + id;
}

function populateScenes(selected = selectedScene) {
  const groups = new Map();
  const add = (label, name, id) => {
    if (!groups.has(label)) {
      const group = document.createElement("optgroup");
      group.label = label;
      groups.set(label, group);
    }
    groups.get(label).append(new Option(name, id));
  };
  for (const entry of catalog) add(entry.dataset, entry.name, datasetSelection(entry.id));
  if (savedBrowserFile) add("Browser files", savedBrowserFile.name, importedId);
  for (const layout of SCENES) add("Synthetic test scenes", layout.name, layout.id);
  scene.replaceChildren(...groups.values());
  scene.value = selected;
}

function prepareControls() {
  populateScenes();
  for (const [index, lane] of lanes.entries()) {
    const card = byId("strategy-template").content.firstElementChild.cloneNode(true);
    card.dataset.lane = lane.id;
    lane.card = card;
    lane.fields = Object.fromEntries(Array.from(card.querySelectorAll("[data-field]"),
      (field) => [field.dataset.field, field]));
    lane.fields.title.textContent = lane.label;
    lane.fields.tab.addEventListener("click", () => {
      active = index;
      render();
    });
    for (const [field, choices, label] of [
      ["view", VIEW_POLICIES, "viewpoint policy"], ["route", ROUTE_PLANNERS, "route planner"],
    ]) {
      const select = lane.fields[field];
      select.setAttribute("aria-label", lane.label + " " + label);
      populate(select, choices, lane[field]);
      select.addEventListener("change", () => {
        active = index;
        if (runs.length && !importBusy) runComparison(false);
      });
    }
    const row = document.createElement("tr");
    row.append(...Array.from({ length: 5 }, (_, cell) => {
      const value = document.createElement(cell === 0 ? "th" : "td");
      if (cell === 0) value.scope = "row";
      return value;
    }));
    lane.metricRow = row;
    byId("metrics").append(row);
    byId("taskList").append(card);
  }
}

function frameAt(run) {
  return run.frames[Math.min(cursor, run.frames.length - 1)];
}

function headingAt(run, frame) {
  const look = frame.path[1] ?? run.frames[frame.step + 1]?.position;
  const trail = run.frames[frame.step - 1]?.position;
  if (look) return Math.atan2(look.y - frame.position.y, look.x - frame.position.x);
  if (trail) return Math.atan2(frame.position.y - trail.y, frame.position.x - trail.x);
  return -Math.PI / 2;
}

function poseAt(run, frame) {
  const following = run.frames[frame.step + 1];
  const angle = headingAt(run, frame);
  const { x, y } = frame.position;
  if (!following || progress === 0 || reducedMotion.matches) return { x: x + .5, y: y + .5, angle };
  const turn = headingAt(run, following) - angle;
  const shortestTurn = Math.atan2(Math.sin(turn), Math.cos(turn));
  const easedTurn = Math.max(0, (progress - .62) / .38);
  return {
    x: x + .5 + (following.position.x - x) * progress,
    y: y + .5 + (following.position.y - y) * progress,
    angle: angle + shortestTurn * easedTurn,
  };
}

function updateReadout() {
  const selected = runs[active];
  const current = frameAt(selected);
  const cacheKey = [runVersion, cursor, active, playing].join(":");
  if (cacheKey === lastReadout) return;
  lastReadout = cacheKey;
  byId("selectedTask").textContent = selected.scene.name + " · " + lanes[active].label;
  byId("phase").textContent = current.step === selected.metrics.steps
    ? states[selected.termination] : current.step === 0 ? "Ready" : "Move " + current.step;
  const move = cursor > current.step ? "Ended at move " + current.step : "Move " + current.step;
  byId("frameTime").textContent = move + " · perspective camera at grid position " + current.position.x + ", " + current.position.y;
  byId("viewerInfo").textContent = number.format(current.observed.length) + " observed grid cells · drag to orbit";
  byId("sceneInfo").textContent = activeMesh() ? "Source mesh · drag to orbit · wheel to zoom" : "Complete scene geometry · drag to orbit · wheel to zoom";
  scrubber.value = cursor;
  scrubber.setAttribute("aria-valuetext", "Move " + cursor + " of " + lastMove);
  byId("clock").textContent = cursor + " / " + lastMove + " moves";
  previous.disabled = cursor === 0;
  next.disabled = cursor === lastMove;
  play.textContent = playing ? "Pause replay" : cursor === lastMove && lastMove > 0 ? "Play again" : "Play replay";

  for (const [index, lane] of lanes.entries()) {
    const run = runs[index];
    const frame = frameAt(run);
    lane.card.toggleAttribute("data-active", active === index);
    lane.fields.tab.setAttribute("aria-pressed", String(active === index));
    lane.fields.score.textContent = percent.format(frame.coverage);
    lane.metricRow.toggleAttribute("data-active", active === index);
    const values = [
      lane.label,
      percent.format(frame.coverage) + " (" + frame.observed.length + "/" + run.metrics.totalCells + ")",
      frame.distance + " cells",
      number.format(frame.waypoints),
      number.format(frame.expanded),
    ];
    for (const [i, text] of values.entries()) lane.metricRow.cells[i].textContent = text;
  }
  drawChart();
}

function drawChart() {
  const surface = canvasSurface(chart);
  if (!surface || !runs.length) return;
  const { context, width, height } = surface;
  const left = 39;
  const right = width - 14;
  const top = 14;
  const bottom = height - 22;
  const xAt = (step) => left + (right - left) * step / Math.max(1, lastMove);
  const yAt = (coverage) => bottom - (bottom - top) * coverage;
  const project = ({ step, coverage }) => [xAt(step), yAt(coverage)];
  context.font = "11px system-ui, sans-serif";
  context.fillStyle = "#a0b2c5";
  context.textAlign = "right";
  for (const level of [0, .25, .5, .75, 1]) {
    const y = yAt(level);
    context.fillText(level * 100 + "%", left - 7, y + 3);
    line(context, [[left, y], [right, y]], (p) => p, "#304252", .75);
  }
  context.textAlign = "center";
  const ticks = new Set([0, Math.round(lastMove * .25), Math.round(lastMove * .5), Math.round(lastMove * .75), lastMove]);
  for (const step of ticks) context.fillText(String(step), xAt(step), bottom + 15);

  for (const [index, run] of runs.entries()) {
    const color = lanes[index].palette.route;
    context.globalAlpha = .30;
    line(context, run.frames, project, color, 1.75);
    context.globalAlpha = 1;
    line(context, run.frames.slice(0, cursor + 1), project, color, 2.1);
    dot(context, ...project(frameAt(run)), 3.4, color, "#152429", 1);
  }
  line(context, [[xAt(cursor), top], [xAt(cursor), bottom]], (p) => p, "#8ea5b3", .85, [2, 3]);
  chart.setAttribute("aria-label", "Coverage by move. Final Strategy A " + percent.format(runs[0].metrics.coverage) + ", Strategy B " + percent.format(runs[1].metrics.coverage) + ".");
}

function render() {
  if (spatial.active) return spatial.draw();
  if (!runs.length) return;
  updateReadout();
  const run = runs[active];
  const frame = frameAt(run);
  const pose = poseAt(run, frame);
  const { palette, label } = lanes[active];
  const degrees = (Math.round(pose.angle * 180 / Math.PI + 90) + 360) % 360;
  const bearing = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"][Math.round(degrees / 45) % 8];
  byId("cameraHeading").textContent = bearing + " " + String(degrees).padStart(3, "0") + "°";
  map.dataset.step = frame.step;
  camera.dataset.step = frame.step;
  camera.dataset.heading = degrees;
  map.setAttribute("aria-label", label + " flight route, position " + frame.position.x + ", " + frame.position.y + ", facing " + bearing);
  camera.setAttribute("aria-label", label + " first-person camera, move " + frame.step + ", facing " + bearing);
  drawFlightMap(map, run, frame, pose, mapView, palette);
  const mesh = activeMesh();
  if (mesh) {
    mesh.views.draw(run, frame, pose, meshCanvases, observedView, overviewView, palette, targetMarker.checked, cutaway.checked);
  } else {
    drawOrbit(observed, run, frame, pose, observedView, palette, true);
    drawCamera(camera, run.scene, frame, pose, targetMarker.checked);
    drawOrbit(overview, run, frame, pose, overviewView, palette, false);
  }
}

function pause() {
  playing = false;
  cancelAnimationFrame(animation);
  stepStarted = null;
}

function moveTo(step) {
  cursor = Math.max(0, Math.min(lastMove, step));
  progress = 0;
  render();
}

function animate(now) {
  if (!playing) return;
  const duration = 450 / Number(speed.value);
  if (stepStarted === null) stepStarted = now - progress * duration;
  const elapsed = now - stepStarted;
  if (elapsed >= duration) {
    const moves = Math.floor(elapsed / duration);
    cursor = Math.min(lastMove, cursor + moves);
    stepStarted += duration * moves;
  }
  if (cursor === lastMove) {
    pause();
    render();
    return;
  }
  if (now - lastPaint >= (activeMesh() ? 64 : 29) || elapsed >= duration) {
    progress = (now - stepStarted) / duration;
    lastPaint = now;
    render();
  }
  animation = requestAnimationFrame(animate);
}

function runComparison(reset) {
  pause();
  const note = byId("scene-note");
  note.removeAttribute("data-error");
  const grid = mode === "grid";
  byId("gridBudget").hidden = byId("taskList").hidden = byId("qualityDetails").hidden = !grid;
  showReconstruction();
  if (!grid) {
    runs = [];
    const mesh = activeMesh();
    const layout = mesh?.navigation.scene ?? SCENES.find(({ id }) => id === selectedScene);
    const controlMode = mode === "external" ? "external" : "manual";
    if (spatial.active && spatial.layout === layout && spatial.mesh === mesh) {
      spatial.setControlMode(controlMode);
    } else {
      spatial.setControlMode(controlMode);
      updateReconstruction(null);
      byId("spatialLegend").hidden = true;
      for (const control of [play, scrubber, previous, next, byId("latest"), byId("export")]) control.disabled = true;
      return spatial.open({ mesh, layout });
    }
    return;
  }
  spatial.close();
  updateReconstruction(null);
  try {
    const steps = Number(budget.value);
    const mesh = activeMesh();
    const layout = mesh ? { scene: mesh.navigation.scene } : { sceneId: selectedScene };
    runs = lanes.map(({ fields }) => simulate({
      ...layout, viewPolicy: fields.view.value, routePlanner: fields.route.value, steps,
    }));
    byId("cutawayControl").hidden = !mesh;
    byId("cameraViewport").toggleAttribute("data-mesh", Boolean(mesh));
    const source = mesh?.source ?? "Synthetic scene";
    byId("scene-source").textContent = source;
    byId("scene-source").title = source;
    runVersion += 1;
    lastMove = Math.max(...runs.map((run) => run.metrics.steps));
    scrubber.max = lastMove;
    scrubber.step = 1;
    delete camera.dataset.position;
    delete camera.dataset.pitch;
    delete camera.dataset.bodyYaw;
    scrubber.disabled = play.disabled = lastMove === 0;
    byId("latest").disabled = lastMove === 0;
    byId("latest").textContent = "Last move";
    byId("export").disabled = false;
    note.textContent = mesh ? source + " · " + (mesh.fromSidecar ? "Navigation grid from JSON" : "Navigation grid derived from the source mesh") : runs[0].scene.description;
    moveTo(reset ? 0 : cursor);
  } catch (error) {
    note.dataset.error = "";
    note.textContent = error.message;
  }
}

function setImportBusy(busy) {
  importBusy = busy;
  byId("sceneImport").setAttribute("aria-busy", String(busy));
  spatial.setSceneLoading(busy);
  for (const button of modeButtons) button.disabled = busy;
  for (const control of [scene, sceneFile, navigationFile, upAxis, sampleButton, clearScene]) control.disabled = busy;
}

function importMessage(text, isError = false) {
  importStatus.textContent = text;
  importStatus.toggleAttribute("data-error", isError);
}

async function getCatalogResource(path) {
  const url = new URL(path, import.meta.url);
  const response = await fetch(url, { mode: "same-origin", redirect: "error" });
  if (!response.ok) throw new Error("The local scene library could not read this file.");
  return response;
}

async function importScene(getFile, { sample = false, dataset = null, restore = null } = {}) {
  if (importBusy) return;
  pause();
  render();
  setImportBusy(true);
  const note = byId("scene-note");
  const updateStatus = (message, isError = false) => {
    if (dataset) {
      note.textContent = dataset.name + " · " + message;
      note.toggleAttribute("data-error", isError);
    } else {
      importMessage(message, isError);
      if (isError && byId("sceneImport").hidden) {
        note.textContent = message;
        note.dataset.error = "";
      }
    }
  };
  updateStatus(dataset ? "Loading the dataset model…" : sample ? "Opening sample…" : "Reading the GLB…");
  let model;
  let library;
  let views;
  try {
    const [file, [models, navigationTools]] = await Promise.all([
      getFile(), Promise.all([import("./scene-model.mjs"), import("./scene-navigation.mjs")]),
    ]);
    library = models;
    if (!dataset) {
      candidateFile = file;
      clearScene.hidden = false;
    }
    const name = file.name.replace(/\.glb$/i, "") || "Imported scene";
    const metadata = dataset ? { id: dataset.id, name: dataset.name } : { id: importedId, name };
    const axis = dataset?.upAxis ?? restore?.axis ?? upAxis.value;
    model = await library.loadSceneModel(file, axis);
    let sidecar = dataset?.navigationUrl;
    if (!dataset) {
      const previousSidecar = savedBrowserFile?.file === file ? savedBrowserFile.sidecar : null;
      sidecar = restore ? restore.sidecar : navigationFile.files[0] ?? previousSidecar;
    }
    updateStatus(sidecar ? "Checking the navigation grid…" : "Finding a navigable floor…");
    await new Promise((resolve) => setTimeout(resolve, 0));
    if (sidecar?.size > 1024 * 1024) throw new Error("Choose a navigation JSON below 1 MiB.");
    const gridOnly = mode === "grid";
    const triangles = sidecar && gridOnly ? null
      : library.collectSceneTriangles(model.root, navigationTools.MAX_NAVIGATION_TRIANGLES, { gridOnly });
    const navigation = sidecar
      ? navigationTools.parseSceneNavigation(await (dataset ? await getCatalogResource(sidecar) : sidecar).text(), metadata)
      : navigationTools.deriveSceneNavigation(triangles, { ...dataset?.navigationOptions, ...metadata });
    updateStatus("Opening the three-dimensional views…");
    views = new library.MeshSceneViews(model, navigation);
    const old = imported;
    selectedScene = dataset ? datasetSelection(dataset.id) : importedId;
    const source = dataset?.dataset ?? (sample || restore?.sample ? "Bundled GLB sample" : "Browser GLB file");
    imported = {
      navigation, views, triangles, selection: selectedScene, source, fromSidecar: Boolean(sidecar),
      enclosedFlightDomain: dataset?.enclosedFlightDomain === true,
    };
    if (!dataset) savedBrowserFile = { file, name, axis, sidecar, sample: sample || restore?.sample };
    if (dataset) {
      candidateFile = null;
      sceneFile.value = navigationFile.value = "";
    }
    populateScenes();
    resetScenePresentation();
    runComparison(true);
    old?.views.dispose();
    if (!dataset) importMessage(source + " · " + navigation.scene.width + " × " + navigation.scene.height + " navigation cells");
    return true;
  } catch (error) {
    if (views && views !== imported?.views) views.dispose();
    else if (model && !views) library.disposeSceneModel(model.root);
    updateStatus(error.message || "Could not open the scene.", true);
    return false;
  } finally {
    setImportBusy(false);
  }
}

async function loadDataset(entry) {
  scene.value = datasetSelection(entry.id);
  if (imported?.selection === datasetSelection(entry.id)) {
    selectedScene = imported.selection;
    scene.value = selectedScene;
    resetScenePresentation();
    runComparison(true);
    return true;
  }
  const success = await importScene(async () => {
    const response = await getCatalogResource(entry.modelUrl);
    return new File([await response.blob()], entry.id + ".glb", { type: "model/gltf-binary" });
  }, { dataset: entry });
  if (!success) scene.value = selectedScene;
  return success;
}

async function openInitialScene() {
  if (!catalogEndpoint) {
    scene.disabled = false;
    if (mode !== "grid" && await loadSample()) return;
    runComparison(true);
    return;
  }
  const note = byId("scene-note");
  note.textContent = "Opening the local dataset library…";
  let failure;
  try {
    const library = await (await getCatalogResource(catalogEndpoint)).json();
    if (library.schema !== "smartdronescan-scene-library-v1" || !Array.isArray(library.scenes)) {
      throw new Error("Unrecognized local scene library.");
    }
    catalog = library.scenes;
    defaultDatasetId = library.defaultScene;
    populateScenes();
    const entry = catalog.find(({ id }) => id === defaultDatasetId);
    if (entry) {
      byId("selectedTask").textContent = entry.name;
      byId("scene-source").textContent = entry.dataset;
      byId("phase").textContent = "Loading";
    }
    if (entry && await loadDataset(entry)) return;
    failure = note.textContent;
  } catch (error) {
    failure = error.message;
  }
  scene.disabled = false;
  await runComparison(true);
  if (failure) {
    note.textContent = failure + " Showing a synthetic test scene.";
    note.setAttribute("data-error", "");
  }
}

function resetScenePresentation() {
  Object.assign(mapView, { zoom: 1, follow: false, center: null, panX: 0, panY: 0 });
  for (const view of [observedView, overviewView]) Object.assign(view, viewDefaults);
  Object.assign(reconstructionOrbit, reconstructionDefaults);
}

function setFollow(view, toggle, follow) {
  view.follow = follow;
  toggle.checked = follow;
}

function zoom(view, factor) {
  view.zoom = Math.min(4, Math.max(.65, view.zoom * factor));
}

function bindViewport(canvas, { drag, wheel, reset }) {
  let pointer = null;
  canvas.addEventListener("pointerdown", (event) => {
    if (event.button !== 0 || pointer) return;
    pointer = { id: event.pointerId, x: event.clientX, y: event.clientY };
    canvas.setPointerCapture(event.pointerId);
  });
  canvas.addEventListener("pointermove", (event) => {
    if (pointer?.id !== event.pointerId) return;
    const dx = event.clientX - pointer.x;
    const dy = event.clientY - pointer.y;
    pointer.x = event.clientX;
    pointer.y = event.clientY;
    if (dx || dy) {
      drag(dx, dy);
      render();
    }
  });
  canvas.addEventListener("lostpointercapture", () => { pointer = null; });
  canvas.addEventListener("wheel", (event) => {
    event.preventDefault();
    wheel(event.deltaY);
    render();
  }, { passive: false });
  canvas.addEventListener("dblclick", reset);
}

function currentPose() {
  if (spatial.active) return spatial.projectedPose;
  if (!runs.length) return { x: 0, y: 0, angle: 0 };
  return poseAt(runs[active], frameAt(runs[active]));
}

function followMap() {
  Object.assign(mapView, { zoom: 1.6, follow: true, panX: 0, panY: 0 });
}

function fitMap() {
  Object.assign(mapView, { zoom: 1, follow: false, center: null, panX: 0, panY: 0 });
  render();
}

function bindOrbit(canvas, view, prefix) {
  const follow = byId(prefix + "Follow");
  const reset = () => {
    Object.assign(view, viewDefaults);
    setFollow(view, follow, false);
    render();
  };
  follow.addEventListener("change", () => {
    view.follow = follow.checked;
    view.center = follow.checked ? null : currentPose();
    view.zoom = Math.max(view.zoom, 1.15);
    render();
  });
  byId(prefix + "Reset").addEventListener("click", reset);
  byId(prefix + "Drone").addEventListener("click", () => {
    setFollow(view, follow, true);
    view.zoom = 1.5;
    render();
  });
  bindViewport(canvas, {
    drag(dx) {
      if (view.follow) view.center = currentPose();
      setFollow(view, follow, false);
      view.angle -= dx * .011;
    },
    wheel(delta) {
      if (view.follow) view.center = currentPose();
      setFollow(view, follow, false);
      zoom(view, delta < 0 ? 1.14 : .88);
    },
    reset,
  });
}

prepareControls();
function updateModeButtons() {
  document.body.dataset.flightMode = mode;
  for (const button of modeButtons) button.setAttribute("aria-pressed", String(button.dataset.flightMode === mode));
}
updateModeButtons();
for (const button of modeButtons) {
  button.addEventListener("click", () => {
    if (button.dataset.flightMode === mode) return;
    mode = button.dataset.flightMode;
    updateModeButtons();
    const url = new URL(location.href);
    url.searchParams.set("mode", mode);
    window.history.replaceState(null, "", url);
    runComparison(true);
  });
}
byId("showSceneImport").addEventListener("click", (event) => {
  const panel = byId("sceneImport");
  panel.hidden = !panel.hidden;
  event.currentTarget.setAttribute("aria-expanded", String(!panel.hidden));
  if (!panel.hidden) upAxis.focus();
});
scene.addEventListener("change", () => {
  const requested = scene.value;
  if (requested.startsWith("dataset:")) {
    const entry = catalog.find(({ id }) => datasetSelection(id) === requested);
    if (entry) loadDataset(entry);
    return;
  }
  if (requested === importedId && imported?.selection !== importedId && savedBrowserFile) {
    scene.value = selectedScene;
    importScene(() => savedBrowserFile.file, { restore: savedBrowserFile });
    return;
  }
  selectedScene = requested;
  if (requested === importedId && savedBrowserFile) {
    candidateFile = savedBrowserFile.file;
    upAxis.value = savedBrowserFile.axis;
  } else {
    candidateFile = null;
    sceneFile.value = navigationFile.value = "";
  }
  resetScenePresentation();
  runComparison(true);
});
sceneFile.addEventListener("change", () => {
  const file = sceneFile.files[0];
  if (file) importScene(() => file);
});
navigationFile.addEventListener("change", () => {
  if (candidateFile) importScene(() => candidateFile);
  else importMessage("Choose the matching GLB next.");
});
upAxis.addEventListener("change", () => {
  if (candidateFile) importScene(() => candidateFile);
});
function loadSample() {
  if (importBusy) return false;
  sceneFile.value = navigationFile.value = "";
  upAxis.value = "Y";
  return importScene(async () => {
    const response = await fetch(new URL("./examples/inspection-lab.glb", import.meta.url));
    if (!response.ok) throw new Error("Could not open the bundled GLB sample.");
    return new File([await response.blob()], "Inspection Lab.glb", { type: "model/gltf-binary" });
  }, { sample: true });
}
sampleButton.addEventListener("click", loadSample);
byId("examplePracticeScene").addEventListener("click", loadSample);
clearScene.addEventListener("click", async () => {
  if (imported?.selection === importedId) {
    if (spatial.active) spatial.close();
    imported.views.dispose();
    imported = null;
  }
  candidateFile = savedBrowserFile = null;
  sceneFile.value = navigationFile.value = "";
  clearScene.hidden = true;
  importMessage("Choose a self-contained GLB. A navigation JSON is optional. Files stay in this browser.");
  if (selectedScene !== importedId) return populateScenes();
  pause();
  runs = [];
  selectedScene = "studio";
  populateScenes();
  resetScenePresentation();
  const defaultEntry = catalog.find(({ id }) => id === defaultDatasetId);
  if (!defaultEntry || !await loadDataset(defaultEntry)) runComparison(true);
});
budget.addEventListener("change", () => { if (runs.length && !importBusy) runComparison(true); });
play.addEventListener("click", () => {
  if (spatial.active) return spatial.playback();
  if (playing) {
    pause();
    render();
    return;
  }
  if (cursor === lastMove) moveTo(0);
  playing = true;
  render();
  animation = requestAnimationFrame(animate);
});
for (const [control, target, direction] of [
  [previous, () => cursor - 1, -1], [next, () => cursor + 1, 1], [byId("latest"), () => lastMove, 0],
]) {
  control.addEventListener("click", () => {
    if (spatial.active) return spatial.jump(direction);
    pause();
    moveTo(target());
  });
}
speed.addEventListener("change", () => { stepStarted = null; });
scrubber.addEventListener("input", () => {
  if (spatial.active) return spatial.scrub(Number(scrubber.value));
  pause();
  moveTo(Number(scrubber.value));
});
targetMarker.addEventListener("change", render);
cutaway.addEventListener("change", render);
byId("showObservations").addEventListener("change", () => {
  showReconstruction();
  render();
});
reconstructionCutaway.addEventListener("change", showReconstruction);
byId("reconstructionFile").addEventListener("change", ({ target }) => {
  const [file] = target.files;
  target.value = "";
  if (!file || !reconstructionFrame) return;
  layer = "mapper";
  importedReconstruction = {
    file, id: "file-" + performance.now(), runId: reconstructionFrame.runId, label: file.name,
    timeSeconds: reconstructionFrame.time, upAxis: byId("reconstructionAxis").value,
  };
  updateReconstruction(reconstructionFrame);
});
byId("reconstructionAxis").addEventListener("change", ({ target }) => {
  if (!importedReconstruction) return;
  importedReconstruction.upAxis = target.value;
  importedReconstruction.id = "file-" + performance.now();
  updateReconstruction(reconstructionFrame);
});
byId("clearReconstruction").addEventListener("click", () => {
  importedReconstruction = null;
  updateReconstruction(reconstructionFrame);
  byId("reconstructionFile").focus();
});

byId("mapReset").addEventListener("click", fitMap);
byId("mapFocus").addEventListener("click", () => { followMap(); render(); });
byId("mapZoomIn").addEventListener("click", () => { zoom(mapView, 1.2); render(); });
byId("mapZoomOut").addEventListener("click", () => { zoom(mapView, .83); render(); });
bindViewport(map, {
  drag(dx, dy) {
    if (mapView.follow) mapView.center = currentPose();
    mapView.follow = false;
    mapView.panX += dx;
    mapView.panY += dy;
  },
  wheel(delta) { zoom(mapView, delta < 0 ? 1.14 : .88); },
  reset: fitMap,
});
bindOrbit(observed, observedView, "splat");
bindOrbit(overview, overviewView, "scene");
bindViewport(reconstructionCanvas, {
  drag(dx, dy) {
    reconstructionOrbit.angle -= dx * .011;
    reconstructionOrbit.pitch = Math.max(-1.35, Math.min(1.35, reconstructionOrbit.pitch + dy * .008));
    showReconstruction();
  },
  wheel(delta) { zoom(reconstructionOrbit, delta < 0 ? 1.14 : .88); showReconstruction(); },
  reset: resetReconstructionView,
});
function resetReconstructionView() {
  Object.assign(reconstructionOrbit, reconstructionDefaults, activeReconstruction?.fit ? fittedOverview : null);
  showReconstruction();
}
byId("splatReset").addEventListener("click", resetReconstructionView);
byId("alignViews").addEventListener("click", () => {
  followMap();
  for (const [view, toggle] of [[observedView, byId("splatFollow")], [overviewView, byId("sceneFollow")]]) {
    setFollow(view, toggle, true);
    view.angle = -currentPose().angle - Math.PI * .75;
    view.zoom = 1.4;
  }
  if (!reconstructionCanvas.hidden) {
    Object.assign(reconstructionOrbit, { angle: overviewView.angle, pitch: Math.atan(.72) });
    showReconstruction();
  }
  render();
});

for (const button of document.querySelectorAll("[data-fullscreen]")) {
  if (!document.fullscreenEnabled) button.hidden = true;
  button.addEventListener("click", () => {
    byId(button.dataset.fullscreen).requestFullscreen().catch((error) => {
      byId("scene-note").textContent = error.message;
    });
    if (button.dataset.fullscreen === "cameraViewport" && spatial.canPilot) camera.focus({ preventScroll: true });
  });
}
for (const button of document.querySelectorAll("[data-exitfullscreen]")) {
  button.addEventListener("click", () => document.exitFullscreen());
}

byId("export").addEventListener("click", () => {
  const output = spatial.active ? spatial.exportReplay() : {
    schema: "smartdronescan-comparison-v1",
    ...(activeMesh() ? { navigationTransform: activeMesh().navigation.transform, sceneSource: activeMesh().source } : {}),
    runs: runs.map((run, index) => ({ strategy: lanes[index].label, ...run })),
  };
  const link = document.createElement("a");
  link.download = spatial.active ? "smartdronescan-" + output.scene.id + "-flight.json" : "smartdronescan-" + runs[0].scene.id + "-comparison.json";
  link.href = URL.createObjectURL(new Blob([JSON.stringify(output, null, 2)], { type: "application/json" }));
  document.body.append(link);
  link.click();
  link.remove();
  setTimeout(() => URL.revokeObjectURL(link.href), 1000);
});
const resize = new ResizeObserver(() => { render(); drawChart(); showReconstruction(); });
for (const canvas of [map, camera, observed, reconstructionCanvas, overview, chart]) resize.observe(canvas);
openInitialScene();
