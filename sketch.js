const S        = 180;
const FLOOR_Y  = 1.5;
const SCENE_CY = 0.75;

const cam = {
  theta:  0.45,
  phi:    0.55,
  dist:   520,
  tx: 0, ty: 0, tz: 0,
  dragging: false, lx: 0, ly: 0,
};

let sim;

function setup() {
  const cont = document.getElementById('canvas-container');
  createCanvas(cont.clientWidth, cont.clientHeight, WEBGL).parent('canvas-container');
  document.addEventListener('contextmenu', e => e.preventDefault());

  sim = {
    N: 0, pos: null, vel: null, prevPos: null,
    invMass: null, pinned: null,
    edges: [], tets: [], triangles: [], screenPos: null,

    solverType: 'hitman', primitiveType: 'cube', meshType: 'tet', sceneId: 1,
    iterations: 10, stiffness: 0.5, compliance: 0.001,
    friction: 0.3, restitution: 0.3, gravity: 9.8, dt: 1/60,
    paused: false,

    fps: 60, avgError: 0, selfColCount: 0,
    grabbedIdx: -1, grabTarget: [0,0,0],
    adj: null,
  };

  initUI();
  loadScene(1);
}

function draw() {
  const cont = document.getElementById('canvas-container');
  if (abs(width - cont.clientWidth) > 2 || abs(height - cont.clientHeight) > 2)
    resizeCanvas(cont.clientWidth, cont.clientHeight);

  background(13, 13, 26);
  sim.fps = round(frameRate());

  perspective(PI / 3, width / height, 1, 10000);
  const eye = _camEye();
  camera(eye.x, eye.y, eye.z,  cam.tx, cam.ty, cam.tz,  0, 1, 0);

  if (!sim.paused && sim.N > 0) _step();

  push();
    translate(0, -SCENE_CY * S, 0);
    scale(S, S, S);
    _drawMesh();
    _drawFloor();
  pop();

  _cacheScreen();
  updateMetrics();
}

function _camEye() {
  const cp = cos(cam.phi), sp = sin(cam.phi);
  const ct = cos(cam.theta), st = sin(cam.theta);
  return {
    x: cam.tx + cam.dist * sp * ct,
    y: cam.ty - cam.dist * cp,
    z: cam.tz + cam.dist * sp * st,
  };
}

function _step() {
  const { N, pos, vel, prevPos, pinned, invMass, dt, gravity } = sim;
  const gi = sim.grabbedIdx;

  for (let i = 0; i < N * 3; i++) prevPos[i] = pos[i];

  for (let i = 0; i < N; i++) {
    if (pinned[i] || i === gi) continue;
    vel[i*3+1] += gravity * dt;
    pos[i*3]   += vel[i*3]   * dt;
    pos[i*3+1] += vel[i*3+1] * dt;
    pos[i*3+2] += vel[i*3+2] * dt;
  }

  if (gi >= 0) {
    pos[gi*3]   = sim.grabTarget[0];
    pos[gi*3+1] = sim.grabTarget[1];
    pos[gi*3+2] = sim.grabTarget[2];
    if (!pinned[gi]) invMass[gi] = 0;
  }

  if      (sim.solverType === 'hitman') sim.avgError = solveHitman(sim);
  else if (sim.solverType === 'pbd')    sim.avgError = solvePBD(sim);
  else if (sim.solverType === 'xpbd')   sim.avgError = solveXPBD(sim);
  else if (sim.solverType === 'vbd')    sim.avgError = solveVBD(sim);
  else                                  sim.avgError = solvePD(sim);

  if (gi >= 0) {
    if (!pinned[gi]) invMass[gi] = 1;
    prevPos[gi*3]   = pos[gi*3];
    prevPos[gi*3+1] = pos[gi*3+1];
    prevPos[gi*3+2] = pos[gi*3+2];
  }

  solveFloor(sim);
  sim.selfColCount = solveSelfCollisions(sim);

  const d = 0.999;
  for (let i = 0; i < N; i++) {
    if (pinned[i] || i === gi) continue;
    vel[i*3]   = (pos[i*3]   - prevPos[i*3])   / dt * d;
    vel[i*3+1] = (pos[i*3+1] - prevPos[i*3+1]) / dt * d;
    vel[i*3+2] = (pos[i*3+2] - prevPos[i*3+2]) / dt * d;
  }
}

function _cacheScreen() {
  if (!sim.screenPos || sim.screenPos.length < sim.N * 2)
    sim.screenPos = new Float32Array(sim.N * 2);

  const eye = _camEye();
  const ex = eye.x, ey = eye.y, ez = eye.z;

  let fdx = cam.tx - ex, fdy = cam.ty - ey, fdz = cam.tz - ez;
  const fl = Math.sqrt(fdx*fdx + fdy*fdy + fdz*fdz);
  fdx /= fl; fdy /= fl; fdz /= fl;

  const rl = Math.sqrt(fdz*fdz + fdx*fdx);
  const rdx = -fdz / rl, rdz = fdx / rl;

  const udx = -rdz * fdy;
  const udy = rdz * fdx - rdx * fdz;
  const udz =  rdx * fdy;

  const f = 1.0 / Math.tan(Math.PI / 6);
  const asp = width / height;

  for (let i = 0; i < sim.N; i++) {
    const wx = sim.pos[i*3] * S;
    const wy = sim.pos[i*3+1] * S - SCENE_CY * S;
    const wz = sim.pos[i*3+2] * S;

    const dx = wx - ex, dy = wy - ey, dz = wz - ez;

    const cx  = dx*rdx          + dz*rdz;
    const cy  = dx*udx + dy*udy + dz*udz;
    const cz  = dx*fdx + dy*fdy + dz*fdz;

    if (cz <= 0) { sim.screenPos[i*2] = sim.screenPos[i*2+1] = -9999; continue; }

    sim.screenPos[i*2]   = (1 + f * cx / (asp * cz)) * 0.5 * width;
    sim.screenPos[i*2+1] = (1 + f * cy / cz)         * 0.5 * height;
  }
}

function _drawMesh() {
  const { N, pos, pinned, edges, grabbedIdx } = sim;
  if (N === 0) return;

  noFill();
  strokeWeight(1.5);
  for (const e of edges) {
    const a = e.a, b = e.b;
    const dx = pos[b*3]-pos[a*3], dy = pos[b*3+1]-pos[a*3+1], dz = pos[b*3+2]-pos[a*3+2];
    const stretch = abs(sqrt(dx*dx+dy*dy+dz*dz) - e.restLen) / max(e.restLen, 0.0001);
    stroke(
      min(255, 60  + stretch * 1400),
      max(0,   210 - stretch * 900),
      max(30,  240 - stretch * 200)
    );
    line(pos[a*3], pos[a*3+1], pos[a*3+2],
         pos[b*3], pos[b*3+1], pos[b*3+2]);
  }

  noStroke();
  for (let i = 0; i < N; i++) {
    if      (i === grabbedIdx) fill(255, 220, 0);
    else if (pinned[i])        fill(255, 70,  70);
    else                       fill(80, 150, 255);
    push();
      translate(pos[i*3], pos[i*3+1], pos[i*3+2]);
      sphere(0.04, 6, 5);
    pop();
  }
}

function _drawFloor() {
  const sz = 3.0, step = 0.3, fy = FLOOR_Y;
  strokeWeight(1);
  stroke(20, 70, 25, 180);
  noFill();
  for (let x = -sz; x <= sz + 0.001; x += step)
    line(x, fy, -sz,  x, fy,  sz);
  for (let z = -sz; z <= sz + 0.001; z += step)
    line(-sz, fy, z,  sz, fy, z);
}

function mousePressed(event) {
  if (!event || event.target.tagName !== 'CANVAS') return;
  const btn = event.button;
  if (btn === 0 && keyIsDown(CONTROL)) {
    _togglePin(); return false;
  }
  if (btn === 0) {
    _startGrab(); return false;
  }
  if (btn === 2) {
    cam.dragging = true; cam.lx = mouseX; cam.ly = mouseY;
    return false;
  }
}

function mouseDragged() {
  if (sim.grabbedIdx >= 0) {
    _updateGrab(); return false;
  }
  if (cam.dragging) {
    cam.theta += (mouseX - cam.lx) * 0.007;
    cam.phi   -= (mouseY - cam.ly) * 0.007;
    cam.phi    = constrain(cam.phi, 0.05, PI * 0.9);
    cam.lx = mouseX; cam.ly = mouseY;
    return false;
  }
}

function mouseReleased(event) {
  if (!event || event.button === 2) cam.dragging = false;
  if (!event || event.button === 0) sim.grabbedIdx = -1;
}

function mouseWheel(e) {
  cam.dist = constrain(cam.dist + e.delta * 0.3, 100, 3000);
  return false;
}

function keyPressed() {
  if (key === 'r' || key === 'R') loadScene(sim.sceneId);
}

function windowResized() {
  const cont = document.getElementById('canvas-container');
  resizeCanvas(cont.clientWidth, cont.clientHeight);
}

function _togglePin() {
  if (!sim.screenPos) return;
  let best = -1, minD = 40 * 40;
  for (let i = 0; i < sim.N; i++) {
    const d2 = (sim.screenPos[i*2]-mouseX)**2 + (sim.screenPos[i*2+1]-mouseY)**2;
    if (d2 < minD) { minD = d2; best = i; }
  }
  if (best < 0) return;
  if (sim.pinned[best]) {
    sim.pinned[best] = 0;
    sim.invMass[best] = 1;
  } else {
    sim.pinned[best] = 1;
    sim.invMass[best] = 0;
    sim.vel[best*3] = sim.vel[best*3+1] = sim.vel[best*3+2] = 0;
  }
}

function _startGrab() {
  if (!sim.screenPos) return;
  let best = -1, minD = 40 * 40;
  for (let i = 0; i < sim.N; i++) {
    const d2 = (sim.screenPos[i*2]-mouseX)**2 + (sim.screenPos[i*2+1]-mouseY)**2;
    if (d2 < minD) { minD = d2; best = i; }
  }
  if (best >= 0) {
    sim.grabbedIdx = best;
    sim.grabTarget = [sim.pos[best*3], sim.pos[best*3+1], sim.pos[best*3+2]];
  }
}

function _updateGrab() {
  if (sim.grabbedIdx < 0) return;

  const i   = sim.grabbedIdx;
  const eye = _camEye();

  let fdx = cam.tx - eye.x, fdy = cam.ty - eye.y, fdz = cam.tz - eye.z;
  const fl = Math.sqrt(fdx*fdx + fdy*fdy + fdz*fdz);
  fdx /= fl; fdy /= fl; fdz /= fl;

  const rl  = Math.sqrt(fdz*fdz + fdx*fdx);
  const rdx = -fdz / rl,  rdz = fdx / rl;

  const udx = -rdz * fdy;
  const udy =  rdz * fdx - rdx * fdz;
  const udz =  rdx * fdy;

  const wx = sim.pos[i*3]   * S;
  const wy = sim.pos[i*3+1] * S - SCENE_CY * S;
  const wz = sim.pos[i*3+2] * S;
  const cz = (wx-eye.x)*fdx + (wy-eye.y)*fdy + (wz-eye.z)*fdz;

  const f   = 1.0 / Math.tan(PI / 6);
  const asp = width / height;
  const dcx = (mouseX - pmouseX) * 2 * asp * cz / (f * width);
  const dcy = (mouseY - pmouseY) * 2       * cz / (f * height);

  sim.grabTarget[0] += (dcx * rdx + dcy * udx) / S;
  sim.grabTarget[1] +=               dcy * udy  / S;
  sim.grabTarget[2] += (dcx * rdz + dcy * udz) / S;
}
