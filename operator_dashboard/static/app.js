/* Perspective site schematic driven by the same Isaac telemetry as the operator cards. */
const vsub = (a, b) => a.map((value, index) => value - b[index]);
const vdot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const vcross = (a, b) => [a[1] * b[2] - a[2] * b[1],
                          a[2] * b[0] - a[0] * b[2],
                          a[0] * b[1] - a[1] * b[0]];
const vunit = (vector) => {
  const length = Math.hypot(...vector) || 1;
  return vector.map(value => value / length);
};
const clamp = (value, min, max) => Math.max(min, Math.min(max, value));

class Site3D {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d', {alpha: false});
    this.camera = {azimuth: -0.82, elevation: 0.72, distance: 82};
    this.scenario = null;
    this.marked = new Set();
    this.markPulse = new Map();
    this.deposits = [];
    this.track = [];
    this.position = null;
    this.motion = null;
    this.lastSample = null;
    this.lastUpdateAt = null;
    this.lastYaw = 0;
    this.velocity = [0, 0, 0];
    this.frame = null;
    this.drag = null;
    this.width = 1;
    this.height = 1;
    this.installControls();
    if (typeof ResizeObserver !== 'undefined') {
      new ResizeObserver(() => this.resize()).observe(canvas);
    } else {
      window.addEventListener('resize', () => this.resize());
    }
    this.resize();
  }

  installControls() {
    const canvas = this.canvas;
    canvas.addEventListener('pointerdown', event => {
      if (event.button !== 0) return;
      this.drag = {x: event.clientX, y: event.clientY};
      canvas.setPointerCapture(event.pointerId);
      canvas.classList.add('dragging');
    });
    canvas.addEventListener('pointermove', event => {
      if (!this.drag) return;
      const dx = event.clientX - this.drag.x;
      const dy = event.clientY - this.drag.y;
      this.camera.azimuth += dx * 0.009;
      this.camera.elevation = clamp(this.camera.elevation + dy * 0.007, 0.18, 1.54);
      this.drag = {x: event.clientX, y: event.clientY};
      this.invalidate();
    });
    const endDrag = () => {
      this.drag = null;
      canvas.classList.remove('dragging');
    };
    canvas.addEventListener('pointerup', endDrag);
    canvas.addEventListener('pointercancel', endDrag);
    canvas.addEventListener('wheel', event => {
      event.preventDefault();
      this.camera.distance = clamp(this.camera.distance * Math.exp(event.deltaY * .0012), 48, 180);
      this.invalidate();
    }, {passive: false});
    canvas.addEventListener('dblclick', () => this.resetView());
    canvas.addEventListener('keydown', event => {
      const step = .12;
      if (event.key === 'ArrowLeft') this.camera.azimuth -= step;
      else if (event.key === 'ArrowRight') this.camera.azimuth += step;
      else if (event.key === 'ArrowUp') this.camera.elevation = clamp(this.camera.elevation + step, .18, 1.54);
      else if (event.key === 'ArrowDown') this.camera.elevation = clamp(this.camera.elevation - step, .18, 1.54);
      else if (event.key === '+' || event.key === '=') this.camera.distance = clamp(this.camera.distance * .88, 48, 180);
      else if (event.key === '-') this.camera.distance = clamp(this.camera.distance * 1.12, 48, 180);
      else return;
      event.preventDefault();
      this.invalidate();
    });
  }

  resetView() {
    this.camera = {azimuth: -0.82, elevation: 0.72, distance: 82};
    this.invalidate();
  }

  topView() {
    this.camera.azimuth = -Math.PI / 2;
    this.camera.elevation = 1.53;
    this.camera.distance = 88;
    this.invalidate();
  }

  resize() {
    const bounds = this.canvas.getBoundingClientRect();
    this.width = Math.max(1, bounds.width);
    this.height = Math.max(1, bounds.height);
    const ratio = Math.min(2, window.devicePixelRatio || 1);
    this.canvas.width = Math.round(this.width * ratio);
    this.canvas.height = Math.round(this.height * ratio);
    this.ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
    this.invalidate();
  }

  setScenario(item) {
    if (this.scenario?.id === item?.id) return;
    this.scenario = item;
    this.marked = new Set();
    this.markPulse.clear();
    this.deposits = [];
    this.setTelemetry(null);
    this.resetView();
  }

  setMarked(ids) {
    const next = new Set(ids);
    const now = performance.now();
    for (const id of next) {
      if (!this.marked.has(id)) this.markPulse.set(id, now);
    }
    this.marked = next;
    this.invalidate();
  }

  setDeposits(events) {
    if (JSON.stringify(this.deposits) === JSON.stringify(events)) return;
    this.deposits = events || [];
    this.invalidate();
  }

  setReplayFrame(position, velocity, track) {
    this.motion = null;
    this.position = position;
    this.velocity = velocity;
    this.track = track;
    if (Math.hypot(velocity[0],velocity[1]) > .3) this.lastYaw = Math.atan2(velocity[1],velocity[0]);
    this.invalidate();
  }

  setTelemetry(telemetry) {
    if (!telemetry) {
      if (this.position || this.track.length) {
        this.track = [];
        this.position = null;
        this.motion = null;
        this.lastSample = null;
        this.lastUpdateAt = null;
        this.invalidate();
      }
      return;
    }
    const sample = telemetry.simulation_time_s;
    if (sample === this.lastSample) return;
    const next = telemetry.position_m.map(Number);
    if (next.length !== 3 || !next.every(Number.isFinite)) return;
    this.track = telemetry.track || [];
    this.velocity = telemetry.velocity_m_s || [0, 0, 0];
    if (Math.hypot(this.velocity[0], this.velocity[1]) > .3) {
      this.lastYaw = Math.atan2(this.velocity[1], this.velocity[0]);
    }
    const now = performance.now();
    if (!this.position || sample < (this.lastSample ?? sample) ||
        (this.lastUpdateAt !== null && now - this.lastUpdateAt > 5000)) {
      this.position = next;
      this.motion = null;
    } else {
      const interval = now - this.lastUpdateAt;
      this.motion = {from: [...this.position], to: next, start: now,
                     duration: clamp(interval * 1.05, 350, 1100)};
    }
    this.lastSample = sample;
    this.lastUpdateAt = now;
    this.invalidate();
  }

  invalidate() {
    if (this.frame === null) this.frame = requestAnimationFrame(now => this.animate(now));
  }

  animate(now) {
    this.frame = null;
    if (this.motion) {
      const fraction = clamp((now - this.motion.start) / this.motion.duration, 0, 1);
      this.position = this.motion.from.map((value, index) =>
        value + (this.motion.to[index] - value) * fraction);
      if (fraction >= 1) this.motion = null;
    }
    this.draw();
    const pulseActive = [...this.markPulse.values()].some(start => now - start < 850);
    if (this.motion || pulseActive) this.invalidate();
  }

  view() {
    const c = this.camera;
    const center = this.scenario ?
      [(this.scenario.bounds[0] + this.scenario.bounds[1]) / 2,
       (this.scenario.bounds[2] + this.scenario.bounds[3]) / 2, 0] : [25, 25, 0];
    const position = [center[0] + c.distance * Math.cos(c.elevation) * Math.cos(c.azimuth),
                      center[1] + c.distance * Math.cos(c.elevation) * Math.sin(c.azimuth),
                      center[2] + c.distance * Math.sin(c.elevation)];
    const forward = vunit(vsub(center, position));
    const right = vunit(vcross(forward, [0, 0, 1]));
    const up = vcross(right, forward);
    return {position, forward, right, up,
            focal: this.height / (2 * Math.tan(50 * Math.PI / 360))};
  }

  project(point, view) {
    const offset = vsub(point, view.position);
    const depth = vdot(offset, view.forward);
    if (depth <= .5) return null;
    const scale = view.focal / depth;
    return {x: this.width / 2 + vdot(offset, view.right) * scale,
            y: this.height * .54 - vdot(offset, view.up) * scale, depth, scale};
  }

  polygon(points, view, fill, stroke = null, lineWidth = 1) {
    const projected = points.map(point => this.project(point, view));
    if (projected.some(point => !point)) return;
    const ctx = this.ctx;
    ctx.beginPath();
    ctx.moveTo(projected[0].x, projected[0].y);
    for (const point of projected.slice(1)) ctx.lineTo(point.x, point.y);
    ctx.closePath();
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lineWidth; ctx.stroke(); }
  }

  line(a, b, view, color, width = 1, dash = []) {
    const from = this.project(a, view);
    const to = this.project(b, view);
    if (!from || !to) return;
    const ctx = this.ctx;
    ctx.beginPath();
    ctx.setLineDash(dash);
    ctx.moveTo(from.x, from.y);
    ctx.lineTo(to.x, to.y);
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.stroke();
    ctx.setLineDash([]);
  }

  groundRing(x, y, z, radius, view, fill, stroke, width = 1) {
    const points = Array.from({length: 20}, (_, index) => {
      const angle = index * Math.PI * 2 / 20;
      return [x + radius * Math.cos(angle), y + radius * Math.sin(angle), z];
    });
    this.polygon(points, view, fill, stroke, width);
  }

  drawGround(view) {
    const [xmin, xmax, ymin, ymax] = this.scenario.bounds;
    const surface = this.scenario.surface_color;
    const fill = surface ? `rgb(${surface.map(channel => Math.round(20 + channel * 165)).join(',')})` : '#14343c';
    this.polygon([[xmin, ymin, 0], [xmax, ymin, 0], [xmax, ymax, 0],
                  [xmin, ymax, 0]], view, fill, '#4d8088', 1.5);
    for (let x = xmin + 5; x < xmax; x += 5) {
      this.line([x, ymin, .02], [x, ymax, .02], view, '#31515a', .8);
    }
    for (let y = ymin + 5; y < ymax; y += 5) {
      this.line([xmin, y, .02], [xmax, y, .02], view, '#31515a', .8);
    }
    for (const [x, y] of [[xmin, ymin], [xmin, ymax], [xmax, ymin], [xmax, ymax]]) {
      this.groundRing(x, y, .03, .34, view, '#55c8a4', '#a1ffe3', .8);
    }
    const north = this.project([(xmin + xmax) / 2, ymax + 2, 0], view);
    if (north) {
      this.ctx.fillStyle = '#8db8b9';
      this.ctx.font = '700 11px system-ui';
      this.ctx.fillText('N', north.x - 4, north.y);
    }
  }

  structureHeight(index, obstacle) {
    const span = Math.max(obstacle[1] - obstacle[0], obstacle[3] - obstacle[2]);
    return clamp(2.8 + span * .22 + (index % 2) * .8, 3, 8);
  }

  drawStructures(view) {
    const geometry = this.scenario.geometry || [];
    const objects = geometry.length ? geometry : this.scenario.obstacles.map((box, index) => ({
      shape: 'box', center: [(box[0]+box[1])/2, (box[2]+box[3])/2, 1.5],
      size: [box[1]-box[0], box[3]-box[2], 3], color: [.45,.48,.5],
      name: `Obstacle ${index+1}`
    }));
    const faces = [];
    const rgb = color => `rgb(${color.map(value => Math.round(value*255)).join(',')})`;
    for (const object of objects) {
      if (object.shape === 'mesh') {
        for (const triangle of object.triangles) {
          const points = triangle.map(index => object.vertices[index]);
          const height = Math.max(0, points.reduce((sum, point) => sum+point[2],0)/3-.1);
          const shade = Math.min(1,.79+height*.16);
          const color = rgb(object.color.map(channel => channel*shade));
          const depth = points.reduce((sum, point) => sum +
            vdot(vsub(point, view.position), view.forward),0)/3;
          faces.push({points,color,depth});
        }
        continue;
      }
      const [x,y,z] = object.center;
      const color = rgb(object.color || [.45,.52,.56]);
      const sides = [];
      if (object.shape === 'cylinder') {
        const n = 10, radius = object.radius, bottom = z-object.height/2, top = z+object.height/2;
        const ring = height => Array.from({length:n}, (_,i) => [x+radius*Math.cos(i*2*Math.PI/n),y+radius*Math.sin(i*2*Math.PI/n),height]);
        const lower = ring(bottom), upper = ring(top);
        for (let i=0;i<n;i++) sides.push([lower[i],lower[(i+1)%n],upper[(i+1)%n],upper[i]]);
        sides.push(upper);
      } else {
        const [sx,sy,sz] = object.size;
        const a=x-sx/2,b=x+sx/2,c=y-sy/2,d=y+sy/2,e=z-sz/2,f=z+sz/2;
        sides.push([[a,c,e],[b,c,e],[b,c,f],[a,c,f]],
                   [[b,c,e],[b,d,e],[b,d,f],[b,c,f]],
                   [[b,d,e],[a,d,e],[a,d,f],[b,d,f]],
                   [[a,d,e],[a,c,e],[a,c,f],[a,d,f]],
                   [[a,c,f],[b,c,f],[b,d,f],[a,d,f]]);
      }
      for (const points of sides) {
        const depth = points.reduce((sum, point) => sum + vdot(vsub(point, view.position), view.forward), 0) / points.length;
        faces.push({points, color, depth});
      }
    }
    faces.sort((a,b) => b.depth-a.depth);
    for (const face of faces) this.polygon(face.points, view, face.color, '#bed4cf70', .55);
  }

  drawDeposits(view) {
    const ctx = this.ctx;
    for (const event of this.deposits) {
      const [x,y] = event.actual_position_m || [];
      if (!Number.isFinite(x) || !Number.isFinite(y)) continue;
      const radius = Math.max(.05, Number(event.footprint_radius_m) || .05);
      this.groundRing(x,y,.14,radius,view,'#f4905759','#ffba87',1.4);
      const point = this.project([x,y,.16],view);
      if (point) {
        ctx.beginPath();ctx.arc(point.x,point.y,2.5,0,Math.PI*2);
        ctx.fillStyle = event.verified === false ? '#f5a35a' : '#ff8a57';ctx.fill();
      }
      const target = event.target_m || this.scenario.targets.find(item => item.id === event.point_id);
      if (target) {
        const tx = Array.isArray(target) ? target[0] : target.x;
        const ty = Array.isArray(target) ? target[1] : target.y;
        this.line([tx,ty,.17],[x,y,.17],view,'#ffb885aa',1.1,[2,2]);
      }
    }
  }

  drawTargets(view, now) {
    const ctx = this.ctx;
    for (const target of this.scenario.targets) {
      const point = this.project([target.x, target.y, .12], view);
      if (!point) continue;
      const marked = this.marked.has(target.id);
      const pulse = this.markPulse.get(target.id);
      const pulseFraction = pulse === undefined ? 1 : clamp((now - pulse) / 850, 0, 1);
      const radius = clamp(point.scale * .35, 3, 6);
      if (marked && pulseFraction < 1) {
        ctx.beginPath();
        ctx.arc(point.x, point.y, radius + pulseFraction * 11, 0, Math.PI * 2);
        ctx.strokeStyle = `rgba(95, 239, 187, ${1 - pulseFraction})`;
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
      ctx.beginPath();
      ctx.arc(point.x, point.y, radius + (marked ? 1 : 0), 0, Math.PI * 2);
      ctx.fillStyle = marked ? '#43d8b4' : '#f1bd6e';
      ctx.fill();
      ctx.strokeStyle = marked ? '#cbffed' : '#fff0c9';
      ctx.lineWidth = 1;
      ctx.stroke();
    }
  }

  drawTrack(view) {
    if (!this.track.length) return;
    const points = this.track.map(([x, y]) => this.project([x, y, .1], view)).filter(Boolean);
    if (this.position) {
      const tip = this.project([this.position[0], this.position[1], .1], view);
      if (tip) points.push(tip);
    }
    if (points.length < 2) return;
    const ctx = this.ctx;
    ctx.beginPath();
    ctx.moveTo(points[0].x, points[0].y);
    for (const point of points.slice(1)) ctx.lineTo(point.x, point.y);
    ctx.strokeStyle = '#58e2bf';
    ctx.lineWidth = 2.2;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.stroke();
  }

  drawHome(view) {
    const [x, y] = this.scenario.home;
    this.groundRing(x, y, .08, 1.1, view, '#315c7d', '#a7d7f4', 1.4);
    const point = this.project([x, y, .12], view);
    if (point) {
      this.ctx.fillStyle = '#e4f5ff';
      this.ctx.font = '800 11px system-ui';
      this.ctx.fillText('H', point.x - 4, point.y + 4);
    }
  }

  drawDrone(view) {
    if (!this.position) return;
    const [x, y, z] = this.position;
    const ctx = this.ctx;
    this.groundRing(x, y, .09, .7, view, '#91d9d52e', '#73cfc785', 1);
    this.line([x, y, .12], [x, y, z], view, '#9ae9d1aa', 1.2, [4, 4]);
    const yaw = this.lastYaw;
    const rotorPoints = [];
    for (let index = 0; index < 4; index++) {
      const angle = yaw + Math.PI / 4 + index * Math.PI / 2;
      const rotor = [x + Math.cos(angle) * .92, y + Math.sin(angle) * .92, z + .08];
      rotorPoints.push(rotor);
      this.line([x, y, z], rotor, view, '#d0e4e2', 2.3);
    }
    for (const rotor of rotorPoints) {
      this.groundRing(rotor[0], rotor[1], rotor[2], .38, view,
                      '#8cead02a', '#a9ffe7', 1.2);
    }
    this.line([x, y, z], [x, y, z - .28], view, '#ffbd79', 1.8);
    const body = this.project([x, y, z], view);
    if (!body) return;
    ctx.beginPath();
    ctx.arc(body.x, body.y, 8.5, 0, Math.PI * 2);
    ctx.fillStyle = '#42d8b321';
    ctx.fill();
    ctx.beginPath();
    ctx.arc(body.x, body.y, 4.2, 0, Math.PI * 2);
    ctx.fillStyle = '#ecfffa';
    ctx.fill();
    ctx.strokeStyle = '#3ac99f';
    ctx.lineWidth = 1.6;
    ctx.stroke();
    const label = `X650 · ${z.toFixed(2)} m`;
    ctx.font = '700 11px system-ui';
    const textWidth = ctx.measureText(label).width;
    ctx.fillStyle = '#0b222ae8';
    ctx.fillRect(body.x + 12, body.y - 23, textWidth + 13, 19);
    ctx.fillStyle = '#d5fff0';
    ctx.fillText(label, body.x + 18, body.y - 10);
  }

  draw() {
    const ctx = this.ctx;
    const width = this.width;
    const height = this.height;
    ctx.clearRect(0, 0, width, height);
    const background = ctx.createLinearGradient(0, 0, width, height);
    background.addColorStop(0, '#0e2a33');
    background.addColorStop(1, '#071a23');
    ctx.fillStyle = background;
    ctx.fillRect(0, 0, width, height);
    if (!this.scenario) return;
    const view = this.view();
    this.drawGround(view);
    this.drawStructures(view);
    this.drawTrack(view);
    this.drawDeposits(view);
    this.drawTargets(view, performance.now());
    this.drawHome(view);
    this.drawDrone(view);
  }
}

window.Site3D = Site3D;

const token = document.querySelector('meta[name="operator-token"]').content;
const $ = (id) => document.getElementById(id);
const state = {scenarios: [], status: null, reportRefreshAt: 0, busy: false,
               replay: null, cameraStamp: null, polling: null, stream: null};
const site3d = new Site3D($('site-map'));

async function api(path, method = 'GET', body = undefined) {
  const options = {method, headers: {}};
  if (method !== 'GET') {
    options.headers['Content-Type'] = 'application/json';
    options.headers['X-Operator-Token'] = token;
    options.body = JSON.stringify(body || {});
  }
  const response = await fetch(path, options);
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || data.reason || `HTTP ${response.status}`);
  return data;
}

function toast(message, error = false) {
  const element = $('toast');
  element.textContent = message;
  element.classList.toggle('error', error);
  element.classList.add('visible');
  clearTimeout(toast.timer);
  toast.timer = setTimeout(() => element.classList.remove('visible'), 4500);
}

function format(value, digits = 1) {
  return Number.isFinite(value) ? value.toFixed(digits) : '—';
}

function scenario() {
  return state.scenarios.find(item => item.id === $('scenario').value) || state.scenarios[0];
}

function scenarioDescription(item) {
  if (!item) return '';
  const tags = [`${item.target_count} ground targets`, `${item.obstacles.length} exclusion zones`];
  if (item.route_description) tags.push(item.route_description);
  if (item.failure_probability) tags.push(`${Math.round(item.failure_probability * 100)}% spray fault probability`);
  if (item.deposition_sigma) tags.push('deposition scatter');
  if (item.has_localization_fault) tags.push('localization fault');
  return tags.join(' · ');
}

function renderMap(item, telemetry, markedIds = [], deposits = []) {
  if (!item) return;
  site3d.setScenario(item);
  site3d.setMarked(markedIds);
  site3d.setDeposits(deposits);
  site3d.setTelemetry(telemetry);
}

function updateScenarioPreview() {
  const item = scenario();
  if (!item) return;
  $('route').value = item.default_route_method || (item.id === 'construction_site' ? 'original' : '2opt');
  $('scenario-detail').textContent = scenarioDescription(item);
  $('map-scenario').textContent = item.label.toUpperCase();
  $('targets-total').textContent = `/ ${item.target_count}`;
  $('seed').value = item.seed;
  renderMap(item, null, []);
}

function renderEvents(events) {
  const list = $('events');
  list.textContent = '';
  if (!events.length) {
    const row = document.createElement('li');
    row.className = 'empty-event';
    row.textContent = 'Launch a simulation to see mission events.';
    list.append(row);
    return;
  }
  for (const line of [...events].reverse()) {
    const row = document.createElement('li');
    row.textContent = line.replace(/^\[(?:INFO|WARN|ERROR)\] \[[^\]]+\] \[[^\]]+\]: /, '').slice(0, 210);
    list.append(row);
  }
}

function renderResult(report, error) {
  const parent = $('result-summary');
  parent.textContent = '';
  if (!report) {
    const placeholder = document.createElement('div');
    placeholder.className = 'result-placeholder';
    placeholder.textContent = error ? `Launcher error: ${error}` :
      'Mission results will appear here after the vehicle lands or the run ends.';
    parent.append(placeholder);
    return;
  }
  const banner = document.createElement('div');
  const complete = report.terminal_reason === 'complete';
  banner.className = 'result-banner' + (complete ? '' : report.landed ? ' partial' : ' failed');
  banner.textContent = complete ? 'Mission complete · landed' : `${report.terminal_reason} · ${report.landed ? 'landed' : 'landing unconfirmed'}`;
  parent.append(banner);
  const stats = document.createElement('div');
  stats.className = 'result-stats';
  for (const [label, value] of [['Completed', report.completed], ['Failed', report.failed],
                                ['Blocked', report.blocked], ['Flight time', `${format(report.duration_s, 0)} s`]]) {
    const container = document.createElement('div');
    const strong = document.createElement('strong');
    strong.textContent = String(value);
    const small = document.createElement('span');
    small.textContent = label;
    container.append(strong, small);
    stats.append(container);
  }
  parent.append(stats);
}

function renderDeposits(events = [], item = null) {
  $('deposit-count').textContent = `${events.length} EVENT${events.length === 1 ? '' : 'S'}`;
  const list = $('deposit-list');
  list.replaceChildren();
  if (!events.length) {
    const note = document.createElement('div');
    note.className = 'feature-note';
    note.textContent = 'No spray deposits recorded at this point in the mission.';
    list.append(note);
    return;
  }
  for (const event of [...events].reverse()) {
    const target = item?.targets.find(point => point.id === event.point_id);
    const [x,y] = event.actual_position_m;
    const error = Number.isFinite(event.error_m) ? event.error_m :
      target ? Math.hypot(x-target.x,y-target.y) : null;
    const row = document.createElement('div');
    row.className = 'deposit-row';
    const title = document.createElement('strong');
    title.textContent = event.point_id;
    const detail = document.createElement('span');
    detail.textContent = `(${format(x,2)}, ${format(y,2)}) m`;
    const extra = document.createElement('small');
    extra.textContent = `radius ${format(Number(event.footprint_radius_m),2)} m · error ${format(error,3)} m`;
    detail.append(extra);
    row.append(title,detail);
    list.append(row);
  }
}

function renderCamera(data) {
  const image = $('isaac-camera');
  const placeholder = $('camera-placeholder');
  const available = Boolean(data.camera_stamp && data.run?.camera);
  $('camera-state').textContent = available ? 'LIVE FRAMES' : data.run?.camera ? 'WAITING' : 'OFF';
  image.hidden = !available;
  placeholder.hidden = available;
  if (!available) {
    placeholder.textContent = data.run?.camera ? 'Waiting for the first rendered Isaac frame…' :
      'Enable Capture Isaac camera before starting a mission to see rendered frames here.';
    state.cameraStamp = null;
  } else if (state.cameraStamp !== data.camera_stamp) {
    image.src = `/api/camera/latest.png?v=${data.camera_stamp}`;
    state.cameraStamp = data.camera_stamp;
  }
}

function renderStatus(data) {
  state.status = data;
  if (state.replay) return;
  const active = data.active;
  const run = data.run;
  const telemetry = data.telemetry;
  const badge = $('state-badge');
  badge.className = `state-badge ${data.state}`;
  badge.lastElementChild.textContent = data.state.toUpperCase();
  $('start-btn').disabled = active || state.busy;
  $('cancel-btn').disabled = !active || !telemetry || run.cancel_requested || data.state === 'stopping';
  $('stop-btn').disabled = !active;
  for (const id of ['scenario', 'route', 'seed', 'headless']) $(id).disabled = active;
  if (run && active && $('scenario').value !== run.scenario) $('scenario').value = run.scenario;
  $('mission-id').textContent = run ? run.mission_id : 'No active mission';
  const simSeconds = telemetry?.simulation_time_s || 0;
  $('sim-clock').textContent = `${String(Math.floor(simSeconds / 60)).padStart(2, '0')}:${String(Math.floor(simSeconds % 60)).padStart(2, '0')}`;
  const total = run?.target_count || scenario()?.target_count || 0;
  const marked = run?.progress || 0;
  $('targets-marked').textContent = String(marked);
  $('targets-total').textContent = `/ ${total}`;
  $('progress-track').firstElementChild.style.width = `${total ? 100 * marked / total : 0}%`;
  $('battery-soc').textContent = telemetry ? format(100 * telemetry.battery_soc, 0) : '—';
  $('battery-track').firstElementChild.style.width = `${telemetry ? Math.max(0, Math.min(100, 100 * telemetry.battery_soc)) : 0}%`;
  $('battery-voltage').textContent = telemetry ? `${format(telemetry.battery_v)} V` : '— V';
  $('battery-current').textContent = telemetry ? `${format(telemetry.battery_current_a)} A` : '— A';
  $('altitude').textContent = telemetry ? format(telemetry.position_m[2], 2) : '—';
  $('position').textContent = telemetry ? `${format(telemetry.position_m[0])}, ${format(telemetry.position_m[1])} m` : '—, —';
  $('distance').textContent = telemetry ? format(telemetry.actual_distance_m, 1) : '—';
  $('throttle').textContent = telemetry ? `${format(telemetry.throttle_mean * 100, 0)} %` : '— %';
  const mapItem = active ? state.scenarios.find(item => item.id === run.scenario) : scenario();
  if (mapItem) {
    $('map-scenario').textContent = mapItem.label.toUpperCase();
    $('scenario-detail').textContent = scenarioDescription(mapItem);
    const sameRun = run?.scenario === mapItem.id;
    const deposits = sameRun ? data.deposits || [] : [];
    renderMap(mapItem, sameRun ? telemetry : null, sameRun ? data.marked_ids || [] : [], deposits);
    renderDeposits(deposits, mapItem);
  }
  renderCamera(data);
  renderEvents(data.events || []);
  renderResult(data.report, data.error);
}

function renderReports(reports) {
  const parent = $('report-list');
  parent.textContent = '';
  if (!reports.length) {
    const empty = document.createElement('div');
    empty.className = 'history-empty';
    empty.textContent = 'No mission reports yet.';
    parent.append(empty);
    return;
  }
  for (const report of reports.slice(0, 8)) {
    const link = document.createElement('div');
    link.className = 'report-item';
    const left = document.createElement('div');
    const name = document.createElement('strong');
    name.textContent = report.mission_id;
    const small = document.createElement('small');
    small.textContent = `${report.scenario} · ${report.terminal_reason}`;
    left.append(name, small);
    const count = document.createElement('span');
    count.textContent = `${report.completed}/${report.total}`;
    const actions = document.createElement('div');
    actions.className = 'report-actions';
    const replay = document.createElement('button');
    replay.type = 'button';
    replay.textContent = 'Replay';
    replay.addEventListener('click', () => loadReplay(report.file));
    const json = document.createElement('a');
    json.href = `/api/reports/${encodeURIComponent(report.file)}`;
    json.target = '_blank';
    json.rel = 'noopener';
    json.textContent = 'JSON';
    actions.append(count, replay, json);
    link.append(left, actions);
    parent.append(link);
  }
}

function replayClock(seconds) {
  return `${String(Math.floor(seconds/60)).padStart(2,'0')}:${String(Math.floor(seconds%60)).padStart(2,'0')}`;
}

function replayIndex(samples, time) {
  let low = 0, high = samples.length-1;
  while (low < high) {
    const mid = Math.ceil((low+high)/2);
    if (samples[mid][0] <= time) low = mid;
    else high = mid-1;
  }
  return low;
}

function replaySite(report) {
  const catalogSite = state.scenarios.find(item => item.id === report.scenario) || scenario();
  const records = report.records || [];
  let targets = catalogSite.targets;
  if (records.length && records.every(record =>
    Array.isArray(record.target_m) && record.target_m.length >= 2 &&
    record.target_m.slice(0, 2).every(Number.isFinite))) {
    targets = records.map(record => ({id:record.point_id, x:record.target_m[0], y:record.target_m[1]}));
  }
  return {...catalogSite, id:`replay-${report.mission_id}`, targets, target_count:targets.length};
}

function renderReplayFrame() {
  const replay = state.replay;
  if (!replay || !replay.samples.length) return;
  const {samples, report, deposits} = replay;
  const index = replayIndex(samples, replay.time);
  const first = samples[index];
  const next = samples[Math.min(index+1,samples.length-1)];
  const fraction = next[0] > first[0] ?
    Math.max(0,Math.min(1,(replay.time-first[0])/(next[0]-first[0]))) : 0;
  const sample = first.map((value,column) => value+(next[column]-value)*fraction);
  const item = replay.site;
  const visible = deposits.filter(event => event.simulation_time_s <= replay.time);
  const marked = report.records.filter(record => record.status === 'completed' &&
    record.finished_at_s <= replay.time).map(record => record.point_id);
  const stride = Math.max(1, Math.floor((index+1)/180));
  const track = [];
  for (let i=0;i<=index;i+=stride) track.push([samples[i][1],samples[i][2]]);
  if (index%stride || fraction) track.push([sample[1],sample[2]]);
  site3d.setScenario(item);
  site3d.setMarked(marked);
  site3d.setDeposits(visible);
  site3d.setReplayFrame(sample.slice(1,4),sample.slice(4,7),track);
  renderDeposits(visible,item);
  $('map-scenario').textContent = `${item.label.toUpperCase()} · REPLAY`;
  $('sim-clock').textContent = replayClock(replay.time);
  $('targets-marked').textContent = String(marked.length);
  $('targets-total').textContent = `/ ${item.target_count}`;
  $('progress-track').firstElementChild.style.width = `${100*marked.length/item.target_count}%`;
  $('battery-voltage').textContent = `${format(sample[7])} V`;
  $('battery-current').textContent = `${format(sample[8])} A`;
  $('battery-soc').textContent = format(sample[9]*100,0);
  $('battery-track').firstElementChild.style.width = `${Math.max(0,Math.min(100,sample[9]*100))}%`;
  $('altitude').textContent = format(sample[3],2);
  $('position').textContent = `${format(sample[1])}, ${format(sample[2])} m`;
  $('distance').textContent = format(sample[10]);
  $('throttle').textContent = `${format(sample[11]*100,0)} %`;
  $('replay-time').textContent = `${replayClock(replay.time)} / ${replayClock(replay.end)}`;
  $('replay-scrub').value = String(Math.round(1000*(replay.time-replay.start)/(replay.end-replay.start || 1)));
  $('replay-caption').textContent = `${report.mission_id} · ${index+1} / ${samples.length} samples · ${visible.length} deposits`;
}

function replayTick(now) {
  const replay = state.replay;
  if (!replay || !replay.playing) return;
  const elapsed = Math.min(.2,(now-replay.lastFrame)/1000);
  replay.lastFrame = now;
  replay.time = Math.min(replay.end,replay.time+elapsed*Number($('replay-speed').value));
  renderReplayFrame();
  if (replay.time >= replay.end) {
    replay.playing = false;
    $('replay-play').textContent = '▶ Play';
  } else replay.frame = requestAnimationFrame(replayTick);
}

async function loadReplay(file) {
  try {
    const data = await api(`/api/replay/${encodeURIComponent(file)}`);
    if (!data.samples.length) throw new Error('No telemetry samples in this report');
    if (state.replay?.frame) cancelAnimationFrame(state.replay.frame);
    state.replay = {report:data.report,samples:data.samples,deposits:data.deposits,site:replaySite(data.report),
      start:data.samples[0][0],end:data.samples.at(-1)[0],time:data.samples[0][0],
      playing:false,frame:null,lastFrame:0};
    $('replay-controls').hidden = false;
    $('replay-empty').hidden = true;
    $('replay-exit').hidden = false;
    $('replay-play').textContent = '▶ Play';
    $('state-badge').className = 'state-badge finished';
    $('state-badge').lastElementChild.textContent = 'REPLAY';
    $('mission-id').textContent = data.report.mission_id;
    $('isaac-camera').hidden = true;
    $('camera-placeholder').hidden = false;
    $('camera-placeholder').textContent = 'Rendered camera frames are available during a live camera-enabled mission.';
    $('camera-state').textContent = 'REPLAY';
    renderReplayFrame();
    $('replay-controls').scrollIntoView({behavior:'smooth',block:'nearest'});
  } catch (error) { toast(`Replay unavailable: ${error.message}`,true); }
}

function exitReplay() {
  if (state.replay?.frame) cancelAnimationFrame(state.replay.frame);
  state.replay = null;
  $('replay-controls').hidden = true;
  $('replay-empty').hidden = false;
  $('replay-exit').hidden = true;
  if (state.status) renderStatus(state.status);
}

async function refresh() {
  if (refresh.running) return;
  refresh.running = true;
  try {
    renderStatus(await api('/api/status'));
    if (Date.now() - state.reportRefreshAt > 6000) {
      renderReports((await api('/api/reports')).reports);
      state.reportRefreshAt = Date.now();
    }
  } catch (error) {
    toast(`Connection issue: ${error.message}`, true);
  } finally {
    refresh.running = false;
  }
}

function connectStream() {
  if (!window.EventSource) {
    state.polling = setInterval(refresh,650);
    return;
  }
  const stream = new EventSource('/api/events');
  state.stream = stream;
  stream.addEventListener('status', event => {
    try { renderStatus(JSON.parse(event.data)); }
    catch (error) { toast(`Telemetry update failed: ${error.message}`,true); }
  });
  stream.onerror = () => {
    stream.close();
    state.stream = null;
    if (!state.polling) state.polling = setInterval(refresh,650);
  };
}

async function runAction(path, payload, successMessage) {
  if (state.replay) exitReplay();
  state.busy = true;
  $('start-btn').disabled = true;
  try {
    const result = await api(path, 'POST', payload);
    toast(successMessage || result.reason || 'Request sent');
    await refresh();
  } catch (error) {
    toast(error.message, true);
  } finally {
    state.busy = false;
  }
}

async function initialize() {
  const wallClock = () => $('wall-clock').textContent = new Date().toLocaleTimeString([], {hour12: false});
  wallClock();
  setInterval(wallClock, 1000);
  try {
    const data = await api('/api/scenarios');
    state.scenarios = data.scenarios;
    const select = $('scenario');
    for (const item of data.scenarios) {
      const option = document.createElement('option');
      option.value = item.id;
      option.textContent = `${item.label} · ${item.target_count} targets`;
      select.append(option);
    }
    select.value = 'construction_site';
    select.addEventListener('change', updateScenarioPreview);
    updateScenarioPreview();
    $('view-reset').addEventListener('click', () => site3d.resetView());
    $('view-top').addEventListener('click', () => site3d.topView());
    $('replay-exit').addEventListener('click',exitReplay);
    $('replay-play').addEventListener('click', () => {
      const replay = state.replay;
      if (!replay) return;
      replay.playing = !replay.playing;
      if (replay.playing) {
        if (replay.time >= replay.end) replay.time = replay.start;
        replay.lastFrame = performance.now();
        replay.frame = requestAnimationFrame(replayTick);
      } else if (replay.frame) cancelAnimationFrame(replay.frame);
      $('replay-play').textContent = replay.playing ? 'Ⅱ Pause' : '▶ Play';
    });
    $('replay-scrub').addEventListener('input', event => {
      if (!state.replay) return;
      state.replay.time = state.replay.start +
        (state.replay.end-state.replay.start)*Number(event.target.value)/1000;
      state.replay.lastFrame = performance.now();
      renderReplayFrame();
    });
    $('start-btn').addEventListener('click', () => runAction('/api/start', {
      scenario: select.value, route_method: $('route').value,
      seed: Number($('seed').value), headless: $('headless').checked,
      camera: $('camera-enabled').checked
    }, 'Simulation launch requested'));
    $('cancel-btn').addEventListener('click', () => runAction('/api/cancel', {}, 'Return and landing requested'));
    $('stop-btn').addEventListener('click', () => {
      if (window.confirm('Stop the simulation immediately? The aircraft will not perform a landing.'))
        runAction('/api/stop', {}, 'Simulation stop requested');
    });
    await refresh();
    connectStream();
    setInterval(async () => {
      try { renderReports((await api('/api/reports')).reports); }
      catch (error) { toast(`Report list unavailable: ${error.message}`,true); }
    },6000);
  } catch (error) {
    toast(`Dashboard failed to initialize: ${error.message}`, true);
  }
}

initialize();
