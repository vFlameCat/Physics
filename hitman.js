function solveHitman(sim) {
  const { pos, invMass, edges, iterations } = sim;
  let totalErr = 0;

  for (let iter = 0; iter < iterations; iter++) {
    for (const e of edges) {
      const a = e.a, b = e.b;
      const fa = invMass[a] > 0;
      const fb = invMass[b] > 0;
      if (!fa && !fb) continue;

      const dx = pos[b*3]   - pos[a*3];
      const dy = pos[b*3+1] - pos[a*3+1];
      const dz = pos[b*3+2] - pos[a*3+2];
      const len = Math.sqrt(dx*dx + dy*dy + dz*dz);
      if (len < 1e-10) continue;

      const diff = (len - e.restLen) / len;
      if (iter === iterations - 1) totalErr += Math.abs((len - e.restLen) / e.restLen);

      if (fa && fb) {
        const hd = 0.5 * diff;
        pos[a*3]   += hd * dx;  pos[a*3+1] += hd * dy;  pos[a*3+2] += hd * dz;
        pos[b*3]   -= hd * dx;  pos[b*3+1] -= hd * dy;  pos[b*3+2] -= hd * dz;
      } else if (fa) {
        pos[a*3]   += diff * dx;  pos[a*3+1] += diff * dy;  pos[a*3+2] += diff * dz;
      } else {
        pos[b*3]   -= diff * dx;  pos[b*3+1] -= diff * dy;  pos[b*3+2] -= diff * dz;
      }
    }
  }

  return edges.length > 0 ? (totalErr / edges.length * 100) : 0;
}
