function generateMesh(primitive, meshType) {
  return primitive === 'cube' ? _cube(meshType) : _sphere(meshType);
}

function _blank(positions) {
  const N = positions.length / 3;
  return {
    N, pos: new Float32Array(positions), vel: new Float32Array(N*3),
    prevPos: new Float32Array(N*3), invMass: new Float32Array(N).fill(1),
    pinned: new Uint8Array(N), edges: [], tets: [], triangles: [],
  };
}

function _edgeAdder(mesh) {
  const seen = new Set();
  return function(a, b) {
    const k = a < b ? `${a},${b}` : `${b},${a}`;
    if (seen.has(k)) return;
    seen.add(k);
    const p = mesh.pos;
    const dx=p[b*3]-p[a*3], dy=p[b*3+1]-p[a*3+1], dz=p[b*3+2]-p[a*3+2];
    mesh.edges.push({ a, b, restLen: Math.sqrt(dx*dx+dy*dy+dz*dz) });
  };
}

function _cube(meshType) {
  const R  = 2;
  const SZ = 1.0;
  const N1 = R + 1;
  const vi = (i,j,k) => i + j*N1 + k*N1*N1;

  const pos = [];
  for (let k=0; k<N1; k++)
  for (let j=0; j<N1; j++)
  for (let i=0; i<N1; i++)
    pos.push((i/R - 0.5)*SZ, (j/R)*SZ, (k/R - 0.5)*SZ);

  const mesh = _blank(pos);
  const addE = _edgeAdder(mesh);

  if (meshType === 'tet') {
    for (let k=0; k<R; k++)
    for (let j=0; j<R; j++)
    for (let i=0; i<R; i++) {
      const v = [
        vi(i,j,k),   vi(i+1,j,k),   vi(i+1,j+1,k),   vi(i,j+1,k),
        vi(i,j,k+1), vi(i+1,j,k+1), vi(i+1,j+1,k+1), vi(i,j+1,k+1),
      ];
      const tets = [
        [v[0],v[1],v[2],v[6]], [v[0],v[2],v[3],v[6]],
        [v[0],v[1],v[5],v[6]], [v[0],v[4],v[5],v[6]],
        [v[0],v[3],v[7],v[6]], [v[0],v[4],v[7],v[6]],
      ];
      for (const [a,b,c,d] of tets) {
        mesh.tets.push({a,b,c,d});
        addE(a,b); addE(a,c); addE(a,d);
        addE(b,c); addE(b,d); addE(c,d);
      }
    }
  }

  const tri = (a,b,c) => { mesh.triangles.push({a,b,c}); addE(a,b); addE(b,c); addE(c,a); };
  for (let j=0; j<R; j++)
  for (let s=0; s<R; s++) {
    let [a,b,c,d] = [vi(0,j,s), vi(0,j+1,s), vi(0,j+1,s+1), vi(0,j,s+1)];
    tri(a,b,c); tri(a,c,d);
    [a,b,c,d] = [vi(R,j,s), vi(R,j+1,s), vi(R,j+1,s+1), vi(R,j,s+1)];
    tri(a,c,b); tri(a,d,c);
    [a,b,c,d] = [vi(j,s,0), vi(j+1,s,0), vi(j+1,s+1,0), vi(j,s+1,0)];
    tri(a,c,b); tri(a,d,c);
    [a,b,c,d] = [vi(j,s,R), vi(j+1,s,R), vi(j+1,s+1,R), vi(j,s+1,R)];
    tri(a,b,c); tri(a,c,d);
  }
  for (let i=0; i<R; i++)
  for (let s=0; s<R; s++) {
    let [a,b,c,d] = [vi(i,0,s), vi(i+1,0,s), vi(i+1,0,s+1), vi(i,0,s+1)];
    tri(a,c,b); tri(a,d,c);
    [a,b,c,d] = [vi(i,R,s), vi(i+1,R,s), vi(i+1,R,s+1), vi(i,R,s+1)];
    tri(a,b,c); tri(a,c,d);
  }

  if (meshType === 'surface') _compactMesh(mesh);
  return mesh;
}

function _compactMesh(mesh) {
  const used = new Uint8Array(mesh.N);
  for (const e of mesh.edges)     { used[e.a] = 1; used[e.b] = 1; }
  for (const t of mesh.triangles) { used[t.a] = 1; used[t.b] = 1; used[t.c] = 1; }
  for (const t of mesh.tets)      { used[t.a] = 1; used[t.b] = 1; used[t.c] = 1; used[t.d] = 1; }

  const remap = new Int32Array(mesh.N).fill(-1);
  let newN = 0;
  for (let i = 0; i < mesh.N; i++) if (used[i]) remap[i] = newN++;
  if (newN === mesh.N) return;

  const newPos = new Float32Array(newN * 3);
  for (let i = 0; i < mesh.N; i++) {
    if (remap[i] < 0) continue;
    const ni = remap[i];
    newPos[ni*3] = mesh.pos[i*3]; newPos[ni*3+1] = mesh.pos[i*3+1]; newPos[ni*3+2] = mesh.pos[i*3+2];
  }

  for (const e of mesh.edges)     { e.a = remap[e.a]; e.b = remap[e.b]; }
  for (const t of mesh.triangles) { t.a = remap[t.a]; t.b = remap[t.b]; t.c = remap[t.c]; }
  for (const t of mesh.tets)      { t.a = remap[t.a]; t.b = remap[t.b]; t.c = remap[t.c]; t.d = remap[t.d]; }

  mesh.N       = newN;
  mesh.pos     = newPos;
  mesh.vel     = new Float32Array(newN * 3);
  mesh.prevPos = new Float32Array(newN * 3);
  mesh.invMass = new Float32Array(newN).fill(1);
  mesh.pinned  = new Uint8Array(newN);
}

function _sphere(meshType) {
  const RAD = 0.5;
  const { v: sv, f: sf } = _icosphere(1);

  const pos = [];
  if (meshType === 'tet') pos.push(0,0,0);
  for (const v of sv) pos.push(v[0]*RAD, v[1]*RAD, v[2]*RAD);

  const mesh = _blank(pos);
  const addE = _edgeAdder(mesh);
  const off  = meshType === 'tet' ? 1 : 0;

  for (const [a,b,c] of sf) {
    const ia=a+off, ib=b+off, ic=c+off;
    mesh.triangles.push({a:ia,b:ib,c:ic});
    if (meshType === 'tet') {
      mesh.tets.push({a:0,b:ia,c:ib,d:ic});
      addE(0,ia); addE(0,ib); addE(0,ic);
    }
    addE(ia,ib); addE(ib,ic); addE(ic,ia);
  }
  return mesh;
}

function _icosphere(subs) {
  const t = (1+Math.sqrt(5))/2;
  const n = v => { const l=Math.hypot(...v); return v.map(x=>x/l); };
  let V = [
    [-1,t,0],[1,t,0],[-1,-t,0],[1,-t,0],
    [0,-1,t],[0,1,t],[0,-1,-t],[0,1,-t],
    [t,0,-1],[t,0,1],[-t,0,-1],[-t,0,1],
  ].map(n);
  let F = [
    [0,11,5],[0,5,1],[0,1,7],[0,7,10],[0,10,11],
    [1,5,9],[5,11,4],[11,10,2],[10,7,6],[7,1,8],
    [3,9,4],[3,4,2],[3,2,6],[3,6,8],[3,8,9],
    [4,9,5],[2,4,11],[6,2,10],[8,6,7],[9,8,1],
  ];
  for (let s=0; s<subs; s++) {
    const mid = new Map();
    const m = (a,b) => {
      const k = a < b ? `${a},${b}` : `${b},${a}`;
      if (mid.has(k)) return mid.get(k);
      const idx = V.length;
      V.push(n(V[a].map((x,i)=>(x+V[b][i])/2)));
      mid.set(k,idx); return idx;
    };
    const NF = [];
    for (const [a,b,c] of F) {
      const ab=m(a,b), bc=m(b,c), ca=m(c,a);
      NF.push([a,ab,ca],[b,bc,ab],[c,ca,bc],[ab,bc,ca]);
    }
    F = NF;
  }
  return { v:V, f:F };
}
