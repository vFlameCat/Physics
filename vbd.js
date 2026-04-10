function solveVBD(sim) {
  const { N, pos, invMass, edges, iterations, compliance, dt } = sim;
  const h2 = dt * dt;
  const w  = 1.0 / Math.max(compliance, 1e-8);

  if (!sim.adj) {
    sim.adj = [];
    for (let i = 0; i < N; i++) sim.adj.push([]);
    for (let ei = 0; ei < edges.length; ei++) {
      sim.adj[edges[ei].a].push(ei);
      sim.adj[edges[ei].b].push(ei);
    }
  }
  const adj = sim.adj;

  const yhat = new Float32Array(pos);

  for (let iter = 0; iter < iterations; iter++) {
    for (let i = 0; i < N; i++) {
      if (invMass[i] < 1e-10) continue;

      const mh2 = 1.0 / (invMass[i] * h2);
      const xi = pos[i*3], yi = pos[i*3+1], zi = pos[i*3+2];

      let gx = mh2 * (xi - yhat[i*3]);
      let gy = mh2 * (yi - yhat[i*3+1]);
      let gz = mh2 * (zi - yhat[i*3+2]);

      let h00 = mh2, h11 = mh2, h22 = mh2;
      let h01 = 0.0, h02 = 0.0, h12 = 0.0;

      for (const ei of adj[i]) {
        const e = edges[ei];
        const j  = e.a === i ? e.b : e.a;
        const dx = xi - pos[j*3];
        const dy = yi - pos[j*3+1];
        const dz = zi - pos[j*3+2];
        const s  = Math.sqrt(dx*dx + dy*dy + dz*dz);
        if (s < 1e-10) continue;

        const nx = dx/s, ny = dy/s, nz = dz/s;
        const C  = s - e.restLen;

        gx += w * C * nx;
        gy += w * C * ny;
        gz += w * C * nz;

        const a = Math.max(w * C / s, 0.0);
        const b = w * e.restLen / s;

        h00 += a + b*nx*nx;  h11 += a + b*ny*ny;  h22 += a + b*nz*nz;
        h01 +=     b*nx*ny;  h02 +=     b*nx*nz;  h12 +=     b*ny*nz;
      }

      const det = h00*(h11*h22 - h12*h12)
                - h01*(h01*h22 - h12*h02)
                + h02*(h01*h12 - h11*h02);
      if (Math.abs(det) < 1e-20) continue;

      const id  = 1.0 / det;
      const c00 = (h11*h22 - h12*h12) * id;
      const c11 = (h00*h22 - h02*h02) * id;
      const c22 = (h00*h11 - h01*h01) * id;
      const c01 = (h02*h12 - h01*h22) * id;
      const c02 = (h01*h12 - h11*h02) * id;
      const c12 = (h01*h02 - h00*h12) * id;

      pos[i*3]   -= c00*gx + c01*gy + c02*gz;
      pos[i*3+1] -= c01*gx + c11*gy + c12*gz;
      pos[i*3+2] -= c02*gx + c12*gy + c22*gz;
    }
  }

  let totalErr = 0;
  for (const e of edges) {
    const dx = pos[e.b*3]   - pos[e.a*3];
    const dy = pos[e.b*3+1] - pos[e.a*3+1];
    const dz = pos[e.b*3+2] - pos[e.a*3+2];
    const len = Math.sqrt(dx*dx + dy*dy + dz*dz);
    totalErr += Math.abs(len - e.restLen) / e.restLen;
  }
  return edges.length > 0 ? (totalErr / edges.length * 100) : 0;
}
