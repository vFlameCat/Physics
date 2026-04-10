function solvePD(sim) {
  const { pos, invMass, edges, iterations, compliance, dt } = sim;
  const h2      = dt * dt;
  const inertia = 1.0 / h2;
  const kEdge   = 1.0 / Math.max(compliance, 1e-8);
  const denom   = inertia + kEdge;

  let totalErr = 0;

  for (let iter = 0; iter < iterations; iter++) {
    const forward = iter % 2 === 0;
    const lo = forward ? 0 : edges.length - 1;
    const hi = forward ? edges.length : -1;
    const step = forward ? 1 : -1;

    for (let ei = lo; ei !== hi; ei += step) {
      const e = edges[ei];
      const a = e.a, b = e.b;

      const dx = pos[b*3]   - pos[a*3];
      const dy = pos[b*3+1] - pos[a*3+1];
      const dz = pos[b*3+2] - pos[a*3+2];
      const len = Math.sqrt(dx*dx + dy*dy + dz*dz);
      if (len < 1e-10) continue;

      const C = len - e.restLen;
      if (iter === iterations - 1) totalErr += Math.abs(C / e.restLen);

      const corr = kEdge * C / denom / len;

      if (invMass[a] > 1e-10) {
        pos[a*3]   += corr * dx;
        pos[a*3+1] += corr * dy;
        pos[a*3+2] += corr * dz;
      }
      if (invMass[b] > 1e-10) {
        pos[b*3]   -= corr * dx;
        pos[b*3+1] -= corr * dy;
        pos[b*3+2] -= corr * dz;
      }
    }
  }

  return edges.length > 0 ? (totalErr / edges.length * 100) : 0;
}
