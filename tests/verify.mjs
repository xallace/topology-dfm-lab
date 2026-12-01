/* Model verification suite for Topology Optimization & DfM Lab.
   Run: node tests/verify.mjs
   Tests the app's own FEA, SIMP, DfM projection, audit, contour, and export formulas. */
import assert from 'node:assert/strict';
import { createRequire } from 'node:module';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const require = createRequire(import.meta.url);
const here = path.dirname(fileURLToPath(import.meta.url));
const M = require(path.resolve(here, '..', 'model.js'));

let passed = 0;
function check(name, fn) {
  fn();
  passed++;
  console.log(`  [PASS] ${name}`);
}

console.log('Topology Optimization & DfM Lab · Model Verification\n');

check('1. Q4 plane-stress K0 is strictly symmetric (||K0 - K0^T|| < 1e-14)', () => {
  const K0 = M.elementStiffnessQ4(1.0, 0.3);
  assert.equal(K0.length, 64);
  let maxErr = 0;
  for (let r = 0; r < 8; r++) {
    assert.ok(K0[r * 8 + r] > 0, 'diagonal entry must be positive');
    for (let c = 0; c < 8; c++) {
      const err = Math.abs(K0[r * 8 + c] - K0[c * 8 + r]);
      if (err > maxErr) maxErr = err;
    }
  }
  assert.ok(maxErr < 1e-14, `symmetry error ${maxErr}`);
});

check('2. Q4 K0 annihilates rigid-body X and Y translations (< 1e-14)', () => {
  const K0 = M.elementStiffnessQ4(210e3, 0.3);
  const vx = [1, 0, 1, 0, 1, 0, 1, 0];
  const vy = [0, 1, 0, 1, 0, 1, 0, 1];
  const scale = K0[0];
  for (const v of [vx, vy]) {
    let maxNorm = 0;
    for (let r = 0; r < 8; r++) {
      let s = 0;
      for (let c = 0; c < 8; c++) s += K0[r * 8 + c] * v[c];
      maxNorm = Math.max(maxNorm, Math.abs(s) / scale);
    }
    assert.ok(maxNorm < 1e-14, `translation residual ${maxNorm}`);
  }
});

check('3. Q4 K0 annihilates rigid-body rotation and has positive axial strain energy', () => {
  const K0 = M.elementStiffnessQ4(1.0, 0.3);
  // Corners TL(-1,-1), TR(+1,-1), BR(+1,+1), BL(-1,+1) -> u = (-y, +x)
  const vRot = [1, -1, 1, 1, -1, 1, -1, -1];
  let maxRot = 0;
  for (let r = 0; r < 8; r++) {
    let s = 0;
    for (let c = 0; c < 8; c++) s += K0[r * 8 + c] * vRot[c];
    maxRot = Math.max(maxRot, Math.abs(s));
  }
  assert.ok(maxRot < 1e-14, `rotation residual ${maxRot}`);

  // Pure uniaxial X stretch: TL(0,0), TR(1,0), BR(1,0), BL(0,0)
  const vStretch = [0, 0, 1, 0, 1, 0, 0, 0];
  let energy = 0;
  for (let r = 0; r < 8; r++) {
    for (let c = 0; c < 8; c++) energy += vStretch[r] * K0[r * 8 + c] * vStretch[c];
  }
  // Exact 2D plane-stress strain energy for eps_xx=1, eps_yy=0, gamma_xy=0 is E/(1-nu^2)
  const expected = 1.0 / (1.0 - 0.09);
  assert.ok(Math.abs(energy - expected) < 1e-12, `uniaxial energy ${energy} vs ${expected}`);
});

check('4. Matrix-free PCG solveFE matches exact dense Gaussian elimination on 4x2 mesh (< 1e-7)', () => {
  const nelx = 4, nely = 2;
  const nnx = nelx + 1, nny = nely + 1;
  const ndof = 2 * nnx * nny;
  const fixedMask = new Uint8Array(ndof);
  for (let ny = 0; ny <= nely; ny++) {
    const n = ny * nnx;
    fixedMask[2 * n] = 1;
    fixedMask[2 * n + 1] = 1;
  }
  const F = new Float64Array(ndof);
  F[2 * (1 * nnx + nelx) + 1] = 1.0;
  const xPhys = new Float64Array([1.0, 0.85, 0.4, 0.9, 0.7, 0.3, 0.65, 1.0]);
  const K0 = M.elementStiffnessQ4(1.0, 0.3);
  const elemDofs = M.buildElemDofs(nelx, nely);

  const pcg = M.solveFE({
    nelx, nely, xPhys, penal: 3.0, E0: 1.0, Emin: 1e-9, K0, fixedMask, F, elemDofs,
    tol: 1e-10, maxIter: 600, pcgOnly: true
  });
  const exact = M.solveFEDenseExact({
    nelx, nely, xPhys, penal: 3.0, E0: 1.0, Emin: 1e-9, K0, fixedMask, F, elemDofs
  });

  let maxDiff = 0;
  let maxRef = 0;
  for (let i = 0; i < ndof; i++) {
    maxDiff = Math.max(maxDiff, Math.abs(pcg.u[i] - exact[i]));
    maxRef = Math.max(maxRef, Math.abs(exact[i]));
  }
  const relErr = maxDiff / (maxRef || 1);
  assert.ok(relErr < 1e-7, `PCG vs dense relative error ${relErr}`);
  assert.equal(pcg.usedDirect, false);
});

check('5. solveFE matches solveFEDenseExact on 6x3 mesh with passive void cutout (< 1e-7)', () => {
  const nelx = 6, nely = 3;
  const nnx = nelx + 1, nny = nely + 1;
  const ndof = 2 * nnx * nny;
  const passiveVoid = new Uint8Array(nelx * nely);
  passiveVoid[0 * nelx + 5] = 1;
  passiveVoid[0 * nelx + 4] = 1;
  const fixedMask = new Uint8Array(ndof);
  for (let ny = 0; ny <= nely; ny++) {
    fixedMask[2 * (ny * nnx)] = 1;
    fixedMask[2 * (ny * nnx) + 1] = 1;
  }
  // Lock orphan top-right nodes (5, 0) and (6, 0) adjacent only to void elements
  for (const nx of [5, 6]) {
    fixedMask[2 * (0 * nnx + nx)] = 1;
    fixedMask[2 * (0 * nnx + nx) + 1] = 1;
  }

  const F = new Float64Array(ndof);
  F[2 * (2 * nnx + 6) + 1] = 1.5;
  const xPhys = new Float64Array(nelx * nely);
  for (let e = 0; e < xPhys.length; e++) {
    xPhys[e] = passiveVoid[e] ? 0 : (0.35 + 0.65 * ((e * 7) % 11) / 10);
  }
  const K0 = M.elementStiffnessQ4(1.0, 0.3);
  const elemDofs = M.buildElemDofs(nelx, nely);

  const pcg = M.solveFE({
    nelx, nely, xPhys, penal: 3.0, E0: 1.0, Emin: 1e-9, K0, fixedMask, F, passiveVoid, elemDofs,
    tol: 1e-10, maxIter: 1200, pcgOnly: true
  });
  const exact = M.solveFEDenseExact({
    nelx, nely, xPhys, penal: 3.0, E0: 1.0, Emin: 1e-9, K0, fixedMask, F, passiveVoid, elemDofs
  });
  let maxDiff = 0;
  let maxRef = 0;
  for (let i = 0; i < ndof; i++) {
    maxDiff = Math.max(maxDiff, Math.abs(pcg.u[i] - exact[i]));
    maxRef = Math.max(maxRef, Math.abs(exact[i]));
  }
  assert.ok(maxDiff / maxRef < 1e-7, `6x3 relative error ${maxDiff / maxRef}`);
});

check('6. Equilibrium residual ||F - K u|| / ||F|| < 1e-6 on full cantilever mesh', () => {
  const st = M.createSimState({ preset: 'cantilever', mode: 'unconstrained' });
  const Ku = new Float64Array(st.mesh.ndof);
  M.applyK(
    st.mesh.nelx, st.mesh.nely, st.xPhys, st.config.penal, st.E0, st.Emin,
    st.K0, st.mesh.fixedMask, st.u, Ku, st.mesh.passiveVoid, st.mesh.elemDofs
  );
  let rSq = 0, fSq = 0;
  for (let i = 0; i < st.mesh.ndof; i++) {
    if (!st.mesh.fixedMask[i]) {
      const d = st.mesh.F[i] - Ku[i];
      rSq += d * d;
      fSq += st.mesh.F[i] * st.mesh.F[i];
    }
  }
  assert.ok(Math.sqrt(rSq / fSq) < 1e-6, `residual ${Math.sqrt(rSq / fSq)}`);
});

check('7. SIMP unconstrained optimization strictly reduces compliance across all 4 presets', () => {
  for (const preset of ['cantilever', 'mbb', 'lbracket', 'arch']) {
    const st = M.runOptimizer({ preset, mode: 'unconstrained' }, 18);
    const c0 = st.history[0].compliance;
    const cMid = st.history[6].compliance;
    const cEnd = st.compliance;
    assert.ok(cMid < c0, `${preset}: expected C6 (${cMid}) < C0 (${c0})`);
    assert.ok(cEnd < cMid, `${preset}: expected C18 (${cEnd}) < C6 (${cMid})`);
    assert.ok(cEnd < 0.35 * c0, `${preset}: expected substantial compliance drop`);
    assert.ok(cEnd > st.solidCompliance, `${preset}: porous design compliance must exceed solid reference`);
  }
});

check('8. Volume fraction conservation |mean(x) - Vf| < 2e-3 across all 5 DfM modes', () => {
  const targetVf = 0.42;
  for (const mode of ['unconstrained', 'dfam_overhang', 'cast_single', 'cast_split', 'extrude_sym']) {
    const st = M.runOptimizer({ preset: 'cantilever', mode, volfrac: targetVf }, 16);
    const err = Math.abs(st.volFrac - targetVf);
    assert.ok(err < 2e-3, `${mode}: volFrac=${st.volFrac}, target=${targetVf}, err=${err}`);
  }
});

check('9. cast_single guarantees 0 single-pull undercuts and 0 internal voids on all presets', () => {
  for (const preset of ['cantilever', 'mbb', 'lbracket', 'arch']) {
    const st = M.runOptimizer({ preset, mode: 'cast_single' }, 16);
    assert.equal(st.audit.singlePullUndercuts, 0, `${preset} singlePullUndercuts`);
    assert.equal(st.audit.internalVoids, 0, `${preset} internalVoids`);
    assert.equal(st.audit.overhangViolations, 0, `${preset} overhangViolations`);
    assert.ok(st.compliance < st.history[0].compliance, `${preset} cast_single compliance decreased`);
  }
});

check('10. cast_split guarantees 0 split-mold undercuts and 0 internal voids on all presets', () => {
  for (const preset of ['cantilever', 'mbb', 'lbracket', 'arch']) {
    const st = M.runOptimizer({ preset, mode: 'cast_split' }, 16);
    assert.equal(st.audit.splitPullUndercuts, 0, `${preset} splitPullUndercuts`);
    assert.equal(st.audit.internalVoids, 0, `${preset} internalVoids`);
    assert.ok(st.compliance < st.history[0].compliance, `${preset} cast_split compliance decreased`);
  }
});

check('11. dfam_overhang guarantees 0 >45-deg overhang violations on all presets', () => {
  for (const preset of ['cantilever', 'mbb', 'lbracket', 'arch']) {
    const st = M.runOptimizer({ preset, mode: 'dfam_overhang' }, 16);
    assert.equal(st.audit.overhangViolations, 0, `${preset} overhangViolations`);
    assert.ok(st.compliance < st.history[0].compliance, `${preset} dfam_overhang compliance decreased`);
  }
});

check('12. extrude_sym maintains exact top-bottom Y-symmetry (< 1e-9)', () => {
  const st = M.runOptimizer({ preset: 'mbb', mode: 'extrude_sym' }, 14);
  const { nelx, nely, passiveVoid } = st.mesh;
  let maxSymErr = 0;
  for (let ey = 0; ey < Math.floor(nely / 2); ey++) {
    const my = nely - 1 - ey;
    for (let ex = 0; ex < nelx; ex++) {
      const e1 = ey * nelx + ex;
      const e2 = my * nelx + ex;
      if (!passiveVoid[e1] && !passiveVoid[e2]) {
        maxSymErr = Math.max(maxSymErr, Math.abs(st.xPhys[e1] - st.xPhys[e2]));
      }
    }
  }
  assert.ok(maxSymErr < 1e-9, `Y-symmetry error ${maxSymErr}`);
});

check('13. auditDfM detects synthetic enclosed void, undercut, and overhang violations', () => {
  // 5x5 grid: hollow ring encloses center (2,2) -> 1 internal void
  const ring = new Float64Array(25);
  for (let ey = 1; ey <= 3; ey++) {
    for (let ex = 1; ex <= 3; ex++) {
      ring[ey * 5 + ex] = (ex === 2 && ey === 2) ? 0.0 : 1.0;
    }
  }
  const aRing = M.auditDfM(5, 5, ring, null, 0.5);
  assert.equal(aRing.internalVoids, 1, 'hollow ring encloses 1 cell');
  assert.ok(aRing.singlePullUndercuts >= 4, 'floating ring creates single-pull undercuts');

  // Floating horizontal bar at row 1 (above empty row 2) -> 3 overhang violations
  const bar = new Float64Array(25);
  bar[1 * 5 + 1] = 1; bar[1 * 5 + 2] = 1; bar[1 * 5 + 3] = 1;
  const aBar = M.auditDfM(5, 5, bar, null, 0.5);
  assert.equal(aBar.overhangViolations, 3, '3 floating bar cells violate 45-deg overhang');
  assert.equal(aBar.singlePullUndercuts, 3);
  assert.equal(aBar.splitPullUndercuts, 3);
});

check('14. Marching-squares extractIsoContours returns valid in-bounds segments', () => {
  const st = M.runOptimizer({ preset: 'cantilever', mode: 'unconstrained' }, 12);
  const segs = M.extractIsoContours(st.mesh.nelx, st.mesh.nely, st.xPhys, 0.5, st.mesh.passiveVoid);
  assert.ok(segs.length > 40, `expected >40 contour segments, got ${segs.length}`);
  for (const s of segs) {
    assert.equal(s.length, 4);
    assert.ok(s[0] >= -1e-9 && s[0] <= st.mesh.nelx + 1e-9);
    assert.ok(s[2] >= -1e-9 && s[2] <= st.mesh.nelx + 1e-9);
    assert.ok(s[1] >= -1e-9 && s[1] <= st.mesh.nely + 1e-9);
    assert.ok(s[3] >= -1e-9 && s[3] <= st.mesh.nely + 1e-9);
  }
});

check('15. exportContourSvg produces valid ISO 128 print SVG using only #000000 and #ffffff', () => {
  const st = M.runOptimizer({ preset: 'cantilever', mode: 'dfam_overhang' }, 10);
  const svg = M.exportContourSvg(st);
  assert.ok(svg.startsWith('<?xml version="1.0"'));
  assert.ok(svg.includes('<svg ') && svg.includes('</svg>'));
  assert.ok(svg.includes('<path d="M'));
  const hexes = [...svg.matchAll(/#[0-9a-fA-F]{3,6}\b/g)].map(m => m[0].toLowerCase());
  assert.ok(hexes.length > 0);
  for (const hx of hexes) {
    assert.ok(hx === '#000000' || hx === '#ffffff', `unexpected print color ${hx}`);
  }
});

check('16. exportContourDxf produces valid AutoCAD R12 ASCII DXF with LINE entities', () => {
  const st = M.runOptimizer({ preset: 'mbb', mode: 'cast_single' }, 10);
  const dxf = M.exportContourDxf(st);
  assert.ok(dxf.includes('SECTION\n2\nHEADER'));
  assert.ok(dxf.includes('$INSUNITS\n70\n4'));
  assert.ok(dxf.includes('SECTION\n2\nENTITIES'));
  assert.ok(dxf.includes('0\nLINE\n8\nENVELOPE'));
  assert.ok(dxf.includes('0\nLINE\n8\nCONTOUR'));
  assert.ok(dxf.trim().endsWith('EOF'));
});

check('17. computeHybridManufacturing conserves mass and rewards zero-overhang DfAM', () => {
  const withOH = M.computeHybridManufacturing(58, 2.5, 18);
  const zeroOH = M.computeHybridManufacturing(58, 2.5, 0);
  assert.equal(withOH.routes.length, 3);
  for (const r of withOH.routes) {
    assert.ok(Math.abs((r.partMassKg + r.wasteKg) - r.inputKg) < 1e-9);
    assert.ok(Math.abs(r.buyToFly - r.inputKg / r.partMassKg) < 1e-9);
  }
  const cncBtf = withOH.routes.find(r => r.id === 'cnc').buyToFly;
  const lpbfWith = withOH.routes.find(r => r.id === 'lpbf').buyToFly;
  const lpbfZero = zeroOH.routes.find(r => r.id === 'lpbf').buyToFly;
  assert.ok(cncBtf > 2.2, `CNC hog-out BTF should exceed 2.2, got ${cncBtf}`);
  assert.ok(lpbfZero < lpbfWith, '0-overhang DfAM must reduce LPBF buy-to-fly');
});

check('18. L-Bracket passiveVoid cutout stays strictly zero throughout optimization', () => {
  const st = M.runOptimizer({ preset: 'lbracket', mode: 'unconstrained' }, 12);
  let voidSum = 0;
  for (let e = 0; e < st.mesh.nelem; e++) {
    if (st.mesh.passiveVoid[e]) voidSum += st.xPhys[e];
  }
  assert.equal(voidSum, 0, 'passiveVoid elements must remain identically zero');
  assert.equal(st.mesh.activeCount, 26 * 26 - 15 * 15);
});

console.log(`\n${passed} checks passed.`);
