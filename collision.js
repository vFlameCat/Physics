const SELF_R = 0.05;

function solveFloor(sim) {
  const { N, pos, prevPos, pinned } = sim;
  const e  = sim.restitution;
  const mu = sim.friction;
  const yf = FLOOR_Y;

  for (let i = 0; i < N; i++) {
    if (pinned[i] || pos[i*3+1] < yf) continue;

    const py = pos[i*3+1];
    pos[i*3+1] = yf;

    const dpY = py - prevPos[i*3+1];
    if (dpY <= 0) continue;

    prevPos[i*3+1] = yf + e * dpY;

    const dpx = pos[i*3]   - prevPos[i*3];
    const dpz = pos[i*3+2] - prevPos[i*3+2];
    const dpt = Math.sqrt(dpx*dpx + dpz*dpz);
    if (dpt > 1e-8) {
      const scale = Math.max(0, 1 - mu * dpY / dpt);
      pos[i*3]   = prevPos[i*3] + dpx * scale;
      pos[i*3+2] = prevPos[i*3+2] + dpz * scale;
    }
  }
}

function solveSelfCollisions(sim) {
  const { N, pos, invMass, pinned } = sim;
  const dmin  = 2 * SELF_R;
  const dmin2 = dmin * dmin;
  let count   = 0;

  for (let i = 0; i < N - 1; i++) {
    const ix = pos[i*3], iy = pos[i*3+1], iz = pos[i*3+2];
    for (let j = i + 1; j < N; j++) {
      const dx = pos[j*3]-ix, dy = pos[j*3+1]-iy, dz = pos[j*3+2]-iz;
      const d2 = dx*dx + dy*dy + dz*dz;
      if (d2 >= dmin2 || d2 < 1e-12) continue;

      count++;
      const d    = Math.sqrt(d2);
      const wa   = pinned[i] ? 0 : invMass[i];
      const wb   = pinned[j] ? 0 : invMass[j];
      const wSum = wa + wb;
      if (wSum < 1e-10) continue;

      const c = (dmin - d) / d / wSum;
      if (!pinned[i]) { pos[i*3] -= wa*c*dx; pos[i*3+1] -= wa*c*dy; pos[i*3+2] -= wa*c*dz; }
      if (!pinned[j]) { pos[j*3] += wb*c*dx; pos[j*3+1] += wb*c*dy; pos[j*3+2] += wb*c*dz; }
    }
  }
  return count;
}
