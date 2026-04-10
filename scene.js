function loadScene(id) {
  const mesh      = generateMesh(sim.primitiveType, sim.meshType);
  sim.N           = mesh.N;
  sim.pos         = mesh.pos;
  sim.vel         = mesh.vel;
  sim.prevPos     = mesh.prevPos;
  sim.invMass     = mesh.invMass;
  sim.pinned      = mesh.pinned;
  sim.edges       = mesh.edges;
  sim.tets        = mesh.tets;
  sim.triangles   = mesh.triangles;
  sim.screenPos   = new Float32Array(mesh.N * 2);
  sim.sceneId     = id;
  sim.adj         = null;

  if      (id === 1) _scene1();
  else if (id === 2) _scene2();
  else               _scene3();

  sim.prevPos.set(sim.pos);
}

function _yRange() {
  let lo = Infinity, hi = -Infinity;
  for (let i = 0; i < sim.N; i++) {
    const y = sim.pos[i*3+1];
    if (y < lo) lo = y;
    if (y > hi) hi = y;
  }
  return { lo, hi };
}

function _xRange() {
  let lo = Infinity, hi = -Infinity;
  for (let i = 0; i < sim.N; i++) {
    const x = sim.pos[i*3];
    if (x < lo) lo = x;
    if (x > hi) hi = x;
  }
  return { lo, hi };
}

function _shiftY(dy) {
  for (let i = 0; i < sim.N; i++) sim.pos[i*3+1] += dy;
}

function _pin(i) { sim.pinned[i] = 1; sim.invMass[i] = 0; }

function _scene1() {
  const yr = _yRange();
  _shiftY(0.05 - yr.lo);

  const yr2 = _yRange();
  const h   = yr2.hi - yr2.lo;
  const topEdge = yr2.lo + h * 0.15;

  for (let i = 0; i < sim.N; i++) {
    if (sim.pos[i*3+1] <= topEdge) _pin(i);
  }
}

function _scene2() {
  const yr = _yRange();
  _shiftY(0.05 - yr.lo);

  for (let i = 0; i < sim.N; i++) {
    sim.vel[i*3]   =  0.5;
    sim.vel[i*3+2] = -0.3;
  }
}

function _scene3() {
  for (let i = 0; i < sim.N; i++) sim.pos[i*3] *= 2.4;

  const yr = _yRange();
  _shiftY(0.1 - yr.lo);

  const xr = _xRange();
  const xSpan = xr.hi - xr.lo;
  const lThresh = xr.lo + xSpan * 0.10;
  const rThresh = xr.hi - xSpan * 0.10;

  for (let i = 0; i < sim.N; i++) {
    if (sim.pos[i*3] <= lThresh || sim.pos[i*3] >= rThresh) _pin(i);
  }
}
