function solveXPBD(sim) {
  const { pos, invMass, pinned, edges, iterations, compliance, dt } = sim;
  const alpha = compliance / (dt * dt);
  const lambdas = new Float32Array(edges.length);
  let totalErr = 0;

  for (let iter = 0; iter < iterations; iter++) {
    for (let ei = 0; ei < edges.length; ei++) {
      const e = edges[ei];
      const a = e.a, b = e.b;
      const wa = pinned[a] ? 0 : invMass[a];
      const wb = pinned[b] ? 0 : invMass[b];
      const wSum = wa + wb;
      if (wSum + alpha < 1e-10) continue;

      const dx = pos[b*3]   - pos[a*3];
      const dy = pos[b*3+1] - pos[a*3+1];
      const dz = pos[b*3+2] - pos[a*3+2];
      const len = Math.sqrt(dx*dx + dy*dy + dz*dz);
      if (len < 1e-10) continue;

      const C = len - e.restLen;
      if (iter === iterations - 1) totalErr += Math.abs(C / e.restLen);

      const dLambda = -(C + alpha * lambdas[ei]) / (wSum + alpha);
      lambdas[ei] += dLambda;

      const s = dLambda / len;
      if (!pinned[a]) {
        pos[a*3]   -= wa * s * dx;
        pos[a*3+1] -= wa * s * dy;
        pos[a*3+2] -= wa * s * dz;
      }
      if (!pinned[b]) {
        pos[b*3]   += wb * s * dx;
        pos[b*3+1] += wb * s * dy;
        pos[b*3+2] += wb * s * dz;
      }
    }
  }

  return edges.length > 0 ? (totalErr / edges.length * 100) : 0;
}
