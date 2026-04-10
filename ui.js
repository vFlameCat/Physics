// ui.js — sidebar wiring

function initUI() {
  _group('solver-btns', v => {
    sim.solverType = v;
    document.getElementById('row-stiff').style.display = v === 'pbd'                              ? '' : 'none';
    document.getElementById('row-comp').style.display  = (v === 'xpbd' || v === 'pd' || v === 'vbd') ? '' : 'none';
  });
  _group('prim-btns',  v => { sim.primitiveType = v; loadScene(sim.sceneId); });
  _group('mesh-btns',  v => { sim.meshType = v;      loadScene(sim.sceneId); });
  _group('scene-btns', v => loadScene(parseInt(v)));

  _slider('s-iter',  'v-iter',  v => sim.iterations  = Math.round(v),  v => String(Math.round(v)));
  _slider('s-stiff', 'v-stiff', v => sim.stiffness   = v,  v => v.toFixed(2));
  _slider('s-comp',  'v-comp',  v => sim.compliance  = v,  v => v.toFixed(4));
  _slider('s-fric',  'v-fric',  v => sim.friction    = v,  v => v.toFixed(2));
  _slider('s-rest',  'v-rest',  v => sim.restitution = v,  v => v.toFixed(2));
  _slider('s-grav',  'v-grav',  v => sim.gravity     = v,  v => v.toFixed(2));

  document.getElementById('s-pause').addEventListener('change', e => {
    sim.paused = e.target.checked;
  });
}

function updateMetrics() {
  _set('m-fps', sim.fps);
  _set('m-v',   sim.N);
  _set('m-e',   sim.edges.length);
  _set('m-t',   sim.tets.length);
  _set('m-err', sim.avgError.toFixed(2));
  _set('m-sc',  sim.selfColCount);
}

function _group(id, fn) {
  const g = document.getElementById(id);
  if (!g) return;
  g.querySelectorAll('.btn').forEach(b => {
    b.addEventListener('click', () => {
      g.querySelectorAll('.btn').forEach(x => x.classList.remove('active'));
      b.classList.add('active');
      fn(b.dataset.val);
    });
  });
}

function _slider(elId, lblId, setter, fmt) {
  const el = document.getElementById(elId);
  if (!el) return;
  el.addEventListener('input', () => {
    const v = parseFloat(el.value);
    const lbl = document.getElementById(lblId);
    if (lbl) lbl.textContent = fmt(v);
    setter(v);
  });
}

function _set(id, val) {
  const el = document.getElementById(id);
  if (el) el.textContent = val;
}
