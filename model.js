/* ==========================================================================
   Topology Optimization & DfM Lab — Pure Mathematical & FEA Model
   Q4 bilinear plane-stress FEA, matrix-free Jacobi-PCG solver, SIMP optimality
   criteria with embedded DfM projections (45 deg AM overhang, single-pull and
   split-mold casting, Y-symmetry), marching-squares CAD contours, SVG/DXF
   print exports, and hybrid CNC manufacturing comparison.
   Zero DOM dependencies. Works in browser (window.TopoModel) and Node.
   ========================================================================== */
(function (globalScope) {
  'use strict';

  const DEFAULT_E0 = 1.0;
  const DEFAULT_EMIN = 1e-9;
  const DEFAULT_NU = 0.3;
  const X_MIN = 0.001;

  const DFM_MODES = [
    {
      id: 'unconstrained',
      name: 'Unconstrained',
      short: 'Free SIMP',
      desc: 'Pure compliance minimization with mesh-independency sensitivity filter (r_min).'
    },
    {
      id: 'dfam_overhang',
      name: 'DfAM 45° Overhang',
      short: 'DfAM 45°',
      desc: 'Self-supporting additive filter from build plate (bottom up): zero >45° overhangs.'
    },
    {
      id: 'cast_single',
      name: 'Single-Pull Cast',
      short: '1-Pull Cast',
      desc: 'Open-top single-pull mold (+Y draw): zero undercuts and zero enclosed voids.'
    },
    {
      id: 'cast_split',
      name: 'Split-Mold Cast',
      short: '2-Piece Cast',
      desc: 'Two-piece split mold with mid-height parting line: zero split-mold undercuts.'
    },
    {
      id: 'extrude_sym',
      name: 'Y-Symmetric Rib',
      short: 'Y-Symmetry',
      desc: 'Top-bottom mirror symmetry across horizontal mid-plane for reversible mounting.'
    }
  ];

  const PRESETS = {
    cantilever: {
      id: 'cantilever',
      name: 'Mounting Bracket',
      short: 'Cantilever',
      nelx: 36,
      nely: 18,
      widthMm: 180,
      heightMm: 90,
      thicknessMm: 20,
      volfrac: 0.42,
      penal: 3.0,
      rmin: 1.6,
      keepOuts: true,
      desc: 'Left edge fixed (u_x = u_y = 0), mid-right downward tip load F_y, CNC datum bolt lugs and load boss.'
    },
    mbb: {
      id: 'mbb',
      name: 'Half MBB Beam',
      short: 'MBB Beam',
      nelx: 38,
      nely: 16,
      widthMm: 190,
      heightMm: 80,
      thicknessMm: 20,
      volfrac: 0.45,
      penal: 3.0,
      rmin: 1.6,
      keepOuts: true,
      desc: 'Left symmetry roller (u_x = 0), bottom-right roller (u_y = 0), top-left downward load F_y (Sigmund benchmark).'
    },
    lbracket: {
      id: 'lbracket',
      name: 'L-Bracket Bellcrank',
      short: 'L-Bracket',
      nelx: 26,
      nely: 26,
      widthMm: 130,
      heightMm: 130,
      thicknessMm: 20,
      volfrac: 0.44,
      penal: 3.0,
      rmin: 1.5,
      keepOuts: true,
      desc: 'Upper-right 15 x 15 passive void cutout, top edge clamped, right-tip downward load across re-entrant corner.'
    },
    arch: {
      id: 'arch',
      name: 'Portal / Bridge Arch',
      short: 'Bridge Arch',
      nelx: 38,
      nely: 16,
      widthMm: 190,
      heightMm: 80,
      thicknessMm: 20,
      volfrac: 0.40,
      penal: 3.0,
      rmin: 1.6,
      keepOuts: true,
      desc: 'Bottom-left pin (u_x = u_y = 0), bottom-right roller (u_y = 0), top central load with solid top deck keep-out.'
    }
  };

  /* ------------------------------------------------------------------------
     1. Exact 8x8 Q4 Bilinear Plane-Stress Element Stiffness Matrix
     Unit square element, nodes ordered (TL, TR, BR, BL) in (+x right, +y down):
       node 0: (ex, ey), node 1: (ex+1, ey), node 2: (ex+1, ey+1), node 3: (ex, ey+1)
     Closed-form Sigmund (2001) plane-stress stiffness scaled by E0 / (1 - nu^2).
     ------------------------------------------------------------------------ */
  function elementStiffnessQ4(E0, nu) {
    const E = E0 === undefined ? DEFAULT_E0 : E0;
    const v = nu === undefined ? DEFAULT_NU : nu;
    const k = [
      0.5 - v / 6,
      0.125 + v / 8,
      -0.25 - v / 12,
      -0.125 + (3 * v) / 8,
      -0.25 + v / 12,
      -0.125 - v / 8,
      v / 6,
      0.125 - (3 * v) / 8
    ];
    const idx = [
      0, 1, 2, 3, 4, 5, 6, 7,
      1, 0, 7, 6, 5, 4, 3, 2,
      2, 7, 0, 5, 6, 3, 4, 1,
      3, 6, 5, 0, 7, 2, 1, 4,
      4, 5, 6, 7, 0, 1, 2, 3,
      5, 4, 3, 2, 1, 0, 7, 6,
      6, 3, 4, 1, 2, 7, 0, 5,
      7, 2, 1, 4, 3, 6, 5, 0
    ];
    const scale = E / (1 - v * v);
    const K0 = new Float64Array(64);
    for (let i = 0; i < 64; i++) {
      K0[i] = k[idx[i]] * scale;
    }
    return K0;
  }

  /* ------------------------------------------------------------------------
     2. Mesh & Boundary-Condition Builder
     ------------------------------------------------------------------------ */
  function buildPresetMesh(presetId, keepOuts) {
    const p = PRESETS[presetId] || PRESETS.cantilever;
    const nelx = p.nelx;
    const nely = p.nely;
    const nelem = nelx * nely;
    const nnx = nelx + 1;
    const nny = nely + 1;
    const nnodes = nnx * nny;
    const ndof = 2 * nnodes;

    const passiveVoid = new Uint8Array(nelem);
    const passiveSolid = new Uint8Array(nelem);
    const fixedMask = new Uint8Array(ndof);
    const F = new Float64Array(ndof);
    const supports = [];
    const loads = [];
    const useKeep = keepOuts !== undefined ? Boolean(keepOuts) : Boolean(p.keepOuts);

    const nIdx = (nx, ny) => ny * nnx + nx;
    const eIdx = (ex, ey) => ey * nelx + ex;

    if (p.id === 'cantilever') {
      for (let ny = 0; ny <= nely; ny++) {
        const nid = nIdx(0, ny);
        fixedMask[2 * nid] = 1;
        fixedMask[2 * nid + 1] = 1;
      }
      supports.push({ type: 'fixed-wall', x0: 0, y0: 0, x1: 0, y1: nely });
      const midY = Math.floor(nely / 2);
      const loadNodes = [
        [nelx, midY - 1, 0.25],
        [nelx, midY, 0.50],
        [nelx, midY + 1, 0.25]
      ];
      for (let i = 0; i < loadNodes.length; i++) {
        const [lx, ly, w] = loadNodes[i];
        F[2 * nIdx(lx, ly) + 1] += w;
      }
      loads.push({ x: nelx, y: midY, fx: 0, fy: 1 });
      if (useKeep) {
        for (let ey = 2; ey <= 3; ey++) {
          for (let ex = 0; ex <= 1; ex++) passiveSolid[eIdx(ex, ey)] = 1;
        }
        for (let ey = nely - 4; ey <= nely - 3; ey++) {
          for (let ex = 0; ex <= 1; ex++) passiveSolid[eIdx(ex, ey)] = 1;
        }
        for (let ey = midY - 1; ey <= midY; ey++) {
          for (let ex = nelx - 2; ex <= nelx - 1; ex++) passiveSolid[eIdx(ex, ey)] = 1;
        }
      }
    } else if (p.id === 'mbb') {
      for (let ny = 0; ny <= nely; ny++) {
        fixedMask[2 * nIdx(0, ny)] = 1;
      }
      fixedMask[2 * nIdx(nelx, nely) + 1] = 1;
      supports.push({ type: 'sym-x', x0: 0, y0: 0, x1: 0, y1: nely });
      supports.push({ type: 'roller-y', x: nelx, y: nely });
      F[2 * nIdx(0, 0) + 1] = 0.6;
      F[2 * nIdx(1, 0) + 1] = 0.4;
      loads.push({ x: 0.4, y: 0, fx: 0, fy: 1 });
      if (useKeep) {
        for (let ey = 0; ey <= 1; ey++) {
          for (let ex = 0; ex <= 1; ex++) passiveSolid[eIdx(ex, ey)] = 1;
        }
        for (let ey = nely - 2; ey <= nely - 1; ey++) {
          for (let ex = nelx - 2; ex <= nelx - 1; ex++) passiveSolid[eIdx(ex, ey)] = 1;
        }
      }
    } else if (p.id === 'lbracket') {
      const cutX = 11;
      const cutY = 15;
      for (let ey = 0; ey < cutY; ey++) {
        for (let ex = cutX; ex < nelx; ex++) {
          passiveVoid[eIdx(ex, ey)] = 1;
        }
      }
      for (let nx = 0; nx <= cutX; nx++) {
        const nid = nIdx(nx, 0);
        fixedMask[2 * nid] = 1;
        fixedMask[2 * nid + 1] = 1;
      }
      supports.push({ type: 'fixed-top', x0: 0, y0: 0, x1: cutX, y1: 0 });
      const ly = cutY + 2;
      F[2 * nIdx(nelx, ly - 1) + 1] += 0.25;
      F[2 * nIdx(nelx, ly) + 1] += 0.50;
      F[2 * nIdx(nelx, ly + 1) + 1] += 0.25;
      loads.push({ x: nelx, y: ly, fx: 0, fy: 1 });
      if (useKeep) {
        for (let ey = 0; ey <= 1; ey++) {
          for (let ex = 0; ex < cutX; ex++) passiveSolid[eIdx(ex, ey)] = 1;
        }
        for (let ey = ly - 1; ey <= ly; ey++) {
          for (let ex = nelx - 2; ex <= nelx - 1; ex++) passiveSolid[eIdx(ex, ey)] = 1;
        }
      }
    } else if (p.id === 'arch') {
      const nBL = nIdx(0, nely);
      const nBR = nIdx(nelx, nely);
      fixedMask[2 * nBL] = 1;
      fixedMask[2 * nBL + 1] = 1;
      fixedMask[2 * nBR + 1] = 1;
      supports.push({ type: 'pin', x: 0, y: nely });
      supports.push({ type: 'roller-y', x: nelx, y: nely });
      const midX = Math.floor(nelx / 2);
      F[2 * nIdx(midX - 1, 0) + 1] += 0.25;
      F[2 * nIdx(midX, 0) + 1] += 0.50;
      F[2 * nIdx(midX + 1, 0) + 1] += 0.25;
      loads.push({ x: midX, y: 0, fx: 0, fy: 1 });
      if (useKeep) {
        for (let ex = 0; ex < nelx; ex++) passiveSolid[eIdx(ex, 0)] = 1;
      }
    }

    // Lock orphan nodes (nodes adjacent to zero non-void elements)
    const nodeActive = new Uint8Array(nnodes);
    const elemDofs = new Int32Array(nelem * 8);
    const cmElemDofs = new Int32Array(nelem * 8);
    let activeCount = 0;
    for (let ey = 0; ey < nely; ey++) {
      for (let ex = 0; ex < nelx; ex++) {
        const e = eIdx(ex, ey);
        const n0 = nIdx(ex, ey);
        const n1 = nIdx(ex + 1, ey);
        const n2 = nIdx(ex + 1, ey + 1);
        const n3 = nIdx(ex, ey + 1);
        const base = e * 8;
        elemDofs[base] = 2 * n0;
        elemDofs[base + 1] = 2 * n0 + 1;
        elemDofs[base + 2] = 2 * n1;
        elemDofs[base + 3] = 2 * n1 + 1;
        elemDofs[base + 4] = 2 * n2;
        elemDofs[base + 5] = 2 * n2 + 1;
        elemDofs[base + 6] = 2 * n3;
        elemDofs[base + 7] = 2 * n3 + 1;

        const cn0 = ex * nny + ey;
        const cn1 = (ex + 1) * nny + ey;
        const cn2 = (ex + 1) * nny + ey + 1;
        const cn3 = ex * nny + ey + 1;
        cmElemDofs[base] = 2 * cn0;
        cmElemDofs[base + 1] = 2 * cn0 + 1;
        cmElemDofs[base + 2] = 2 * cn1;
        cmElemDofs[base + 3] = 2 * cn1 + 1;
        cmElemDofs[base + 4] = 2 * cn2;
        cmElemDofs[base + 5] = 2 * cn2 + 1;
        cmElemDofs[base + 6] = 2 * cn3;
        cmElemDofs[base + 7] = 2 * cn3 + 1;

        if (!passiveVoid[e]) {
          activeCount++;
          nodeActive[n0] = 1;
          nodeActive[n1] = 1;
          nodeActive[n2] = 1;
          nodeActive[n3] = 1;
        }
      }
    }
    for (let n = 0; n < nnodes; n++) {
      if (!nodeActive[n]) {
        fixedMask[2 * n] = 1;
        fixedMask[2 * n + 1] = 1;
        F[2 * n] = 0;
        F[2 * n + 1] = 0;
      }
    }

    const rmToCm = new Int32Array(ndof);
    const cmFixed = new Uint8Array(ndof);
    for (let ny = 0; ny < nny; ny++) {
      for (let nx = 0; nx < nnx; nx++) {
        const rmN = ny * nnx + nx;
        const cmN = nx * nny + ny;
        rmToCm[2 * rmN] = 2 * cmN;
        rmToCm[2 * rmN + 1] = 2 * cmN + 1;
        cmFixed[2 * cmN] = fixedMask[2 * rmN];
        cmFixed[2 * cmN + 1] = fixedMask[2 * rmN + 1];
      }
    }

    return {
      presetId: p.id,
      nelx,
      nely,
      nelem,
      nnodes,
      ndof,
      activeCount,
      widthMm: p.widthMm,
      heightMm: p.heightMm,
      thicknessMm: p.thicknessMm,
      passiveVoid,
      passiveSolid,
      fixedMask,
      F,
      elemDofs,
      cmElemDofs,
      rmToCm,
      cmFixed,
      supports,
      loads
    };
  }

  function buildElemDofs(nelx, nely) {
    const nnx = nelx + 1;
    const nelem = nelx * nely;
    const elemDofs = new Int32Array(nelem * 8);
    for (let ey = 0; ey < nely; ey++) {
      for (let ex = 0; ex < nelx; ex++) {
        const e = ey * nelx + ex;
        const n0 = ey * nnx + ex;
        const n1 = n0 + 1;
        const n2 = (ey + 1) * nnx + ex + 1;
        const n3 = n2 - 1;
        const base = e * 8;
        elemDofs[base] = 2 * n0;
        elemDofs[base + 1] = 2 * n0 + 1;
        elemDofs[base + 2] = 2 * n1;
        elemDofs[base + 3] = 2 * n1 + 1;
        elemDofs[base + 4] = 2 * n2;
        elemDofs[base + 5] = 2 * n2 + 1;
        elemDofs[base + 6] = 2 * n3;
        elemDofs[base + 7] = 2 * n3 + 1;
      }
    }
    return elemDofs;
  }

  /* ------------------------------------------------------------------------
     3. Matrix-Free Element-by-Element Stiffness Operator & PCG FEA Solver
     ------------------------------------------------------------------------ */
  function computeElementStiffnesses(xPhys, penal, E0, Emin, passiveVoid, outE) {
    const dE = E0 - Emin;
    const n = xPhys.length;
    for (let e = 0; e < n; e++) {
      if (passiveVoid && passiveVoid[e]) {
        outE[e] = 0;
      } else {
        const xv = xPhys[e];
        outE[e] = Emin + Math.pow(xv, penal) * dE;
      }
    }
    return outE;
  }

  function applyK(nelx, nely, xPhys, penal, E0, Emin, K0, fixedMask, u, out, passiveVoid, elemDofs, elemE) {
    const nelem = nelx * nely;
    const dofs = elemDofs || buildElemDofs(nelx, nely);
    const Evec = elemE || computeElementStiffnesses(xPhys, penal, E0, Emin, passiveVoid, new Float64Array(nelem));
    out.fill(0);

    for (let e = 0; e < nelem; e++) {
      const Ee = Evec[e];
      if (Ee === 0) continue;
      const b = e * 8;
      const d0 = dofs[b],     d1 = dofs[b + 1], d2 = dofs[b + 2], d3 = dofs[b + 3];
      const d4 = dofs[b + 4], d5 = dofs[b + 5], d6 = dofs[b + 6], d7 = dofs[b + 7];
      const u0 = fixedMask[d0] ? 0 : u[d0];
      const u1 = fixedMask[d1] ? 0 : u[d1];
      const u2 = fixedMask[d2] ? 0 : u[d2];
      const u3 = fixedMask[d3] ? 0 : u[d3];
      const u4 = fixedMask[d4] ? 0 : u[d4];
      const u5 = fixedMask[d5] ? 0 : u[d5];
      const u6 = fixedMask[d6] ? 0 : u[d6];
      const u7 = fixedMask[d7] ? 0 : u[d7];

      out[d0] += Ee * (K0[0] * u0 + K0[1] * u1 + K0[2] * u2 + K0[3] * u3 + K0[4] * u4 + K0[5] * u5 + K0[6] * u6 + K0[7] * u7);
      out[d1] += Ee * (K0[8] * u0 + K0[9] * u1 + K0[10] * u2 + K0[11] * u3 + K0[12] * u4 + K0[13] * u5 + K0[14] * u6 + K0[15] * u7);
      out[d2] += Ee * (K0[16] * u0 + K0[17] * u1 + K0[18] * u2 + K0[19] * u3 + K0[20] * u4 + K0[21] * u5 + K0[22] * u6 + K0[23] * u7);
      out[d3] += Ee * (K0[24] * u0 + K0[25] * u1 + K0[26] * u2 + K0[27] * u3 + K0[28] * u4 + K0[29] * u5 + K0[30] * u6 + K0[31] * u7);
      out[d4] += Ee * (K0[32] * u0 + K0[33] * u1 + K0[34] * u2 + K0[35] * u3 + K0[36] * u4 + K0[37] * u5 + K0[38] * u6 + K0[39] * u7);
      out[d5] += Ee * (K0[40] * u0 + K0[41] * u1 + K0[42] * u2 + K0[43] * u3 + K0[44] * u4 + K0[45] * u5 + K0[46] * u6 + K0[47] * u7);
      out[d6] += Ee * (K0[48] * u0 + K0[49] * u1 + K0[50] * u2 + K0[51] * u3 + K0[52] * u4 + K0[53] * u5 + K0[54] * u6 + K0[55] * u7);
      out[d7] += Ee * (K0[56] * u0 + K0[57] * u1 + K0[58] * u2 + K0[59] * u3 + K0[60] * u4 + K0[61] * u5 + K0[62] * u6 + K0[63] * u7);
    }

    for (let i = 0; i < fixedMask.length; i++) {
      if (fixedMask[i]) out[i] = 0;
    }
    return out;
  }

  /* Banded Cholesky direct solver fallback for high-contrast convergence */
  function solveFEBandedDirect(nelx, nely, elemE, K0, fixedMask, F, passiveVoid, cmElemDofs, rmToCm, cmFixedIn) {
    // Column-major node ordering minimizes half-bandwidth to 2 * (nely + 2)
    const nnx = nelx + 1;
    const nny = nely + 1;
    const ndof = 2 * nnx * nny;
    const bw = 2 * (nny + 1) + 1;
    const stride = bw + 1;
    const L = new Float64Array(ndof * stride);
    const rhs = new Float64Array(ndof);

    let mapArr = rmToCm;
    let cmFixed = cmFixedIn;
    if (!mapArr || !cmFixed) {
      mapArr = new Int32Array(ndof);
      cmFixed = new Uint8Array(ndof);
      for (let ny = 0; ny < nny; ny++) {
        for (let nx = 0; nx < nnx; nx++) {
          const rmN = ny * nnx + nx;
          const cmN = nx * nny + ny;
          mapArr[2 * rmN] = 2 * cmN;
          mapArr[2 * rmN + 1] = 2 * cmN + 1;
          cmFixed[2 * cmN] = fixedMask[2 * rmN];
          cmFixed[2 * cmN + 1] = fixedMask[2 * rmN + 1];
        }
      }
    }

    for (let i = 0; i < ndof; i++) {
      rhs[mapArr[i]] = fixedMask[i] ? 0 : F[i];
    }

    const nelem = nelx * nely;
    const loc = new Int32Array(8);
    for (let e = 0; e < nelem; e++) {
      const Ee = elemE[e];
      if (Ee === 0 || (passiveVoid && passiveVoid[e])) continue;
      if (cmElemDofs) {
        const base = e * 8;
        for (let a = 0; a < 8; a++) loc[a] = cmElemDofs[base + a];
      } else {
        const ey = Math.floor(e / nelx);
        const ex = e - ey * nelx;
        const n0 = ex * nny + ey;
        const n1 = (ex + 1) * nny + ey;
        const n2 = (ex + 1) * nny + ey + 1;
        const n3 = ex * nny + ey + 1;
        loc[0] = 2 * n0;     loc[1] = 2 * n0 + 1;
        loc[2] = 2 * n1;     loc[3] = 2 * n1 + 1;
        loc[4] = 2 * n2;     loc[5] = 2 * n2 + 1;
        loc[6] = 2 * n3;     loc[7] = 2 * n3 + 1;
      }

      for (let a = 0; a < 8; a++) {
        const row = loc[a];
        if (cmFixed[row]) continue;
        const rowOff = row * stride;
        const kRow = a * 8;
        for (let b = 0; b < 8; b++) {
          const col = loc[b];
          if (cmFixed[col] || col > row) continue;
          L[rowOff + (row - col)] += Ee * K0[kRow + b];
        }
      }
    }

    for (let i = 0; i < ndof; i++) {
      if (cmFixed[i]) {
        L[i * stride] = 1.0;
        rhs[i] = 0.0;
      }
    }

    // Cholesky factorization in lower band storage: L[i * stride + (i - j)]
    for (let i = 0; i < ndof; i++) {
      const jMin = i > bw ? i - bw : 0;
      const rowOff = i * stride;
      for (let j = jMin; j <= i; j++) {
        let sum = L[rowOff + (i - j)];
        const kMin = jMin > (j - bw) ? jMin : (j - bw);
        const jOff = j * stride;
        for (let k = kMin; k < j; k++) {
          sum -= L[rowOff + (i - k)] * L[jOff + (j - k)];
        }
        if (i === j) {
          L[rowOff] = sum > 1e-18 ? Math.sqrt(sum) : 1e-9;
        } else {
          L[rowOff + (i - j)] = sum / L[jOff];
        }
      }
    }

    // Forward substitution L y = rhs
    const y = new Float64Array(ndof);
    for (let i = 0; i < ndof; i++) {
      let sum = rhs[i];
      const jMin = i > bw ? i - bw : 0;
      const rowOff = i * stride;
      for (let j = jMin; j < i; j++) {
        sum -= L[rowOff + (i - j)] * y[j];
      }
      y[i] = sum / L[rowOff];
    }

    // Backward substitution L^T x = y
    const xCm = new Float64Array(ndof);
    for (let i = ndof - 1; i >= 0; i--) {
      let sum = y[i];
      const jMax = i + bw < ndof - 1 ? i + bw : ndof - 1;
      for (let j = i + 1; j <= jMax; j++) {
        sum -= L[j * stride + (j - i)] * xCm[j];
      }
      xCm[i] = sum / L[i * stride];
    }

    const u = new Float64Array(ndof);
    for (let i = 0; i < ndof; i++) {
      u[i] = fixedMask[i] ? 0 : xCm[mapArr[i]];
    }
    return u;
  }

  function solveFE(params) {
    const nelx = params.nelx;
    const nely = params.nely;
    const xPhys = params.xPhys;
    const penal = params.penal !== undefined ? params.penal : 3.0;
    const E0 = params.E0 !== undefined ? params.E0 : DEFAULT_E0;
    const Emin = params.Emin !== undefined ? params.Emin : DEFAULT_EMIN;
    const K0 = params.K0 || elementStiffnessQ4(E0, DEFAULT_NU);
    const fixedMask = params.fixedMask;
    const F = params.F;
    const passiveVoid = params.passiveVoid || null;
    const elemDofs = params.elemDofs || buildElemDofs(nelx, nely);
    const tol = params.tol !== undefined ? params.tol : 1e-7;
    const maxIter = params.maxIter !== undefined ? params.maxIter : 500;

    const nelem = nelx * nely;
    const ndof = F.length;
    const elemE = computeElementStiffnesses(xPhys, penal, E0, Emin, passiveVoid, new Float64Array(nelem));

    // Diagonal Jacobi preconditioner
    const invDiag = new Float64Array(ndof);
    const diagK = new Float64Array(ndof);
    const kDiag0 = K0[0];
    for (let e = 0; e < nelem; e++) {
      const Ee = elemE[e];
      if (Ee === 0) continue;
      const b = e * 8;
      const add = Ee * kDiag0;
      diagK[elemDofs[b]] += add;
      diagK[elemDofs[b + 1]] += add;
      diagK[elemDofs[b + 2]] += add;
      diagK[elemDofs[b + 3]] += add;
      diagK[elemDofs[b + 4]] += add;
      diagK[elemDofs[b + 5]] += add;
      diagK[elemDofs[b + 6]] += add;
      diagK[elemDofs[b + 7]] += add;
    }
    for (let i = 0; i < ndof; i++) {
      invDiag[i] = (!fixedMask[i] && diagK[i] > 1e-18) ? 1.0 / diagK[i] : 0.0;
    }

    const u = new Float64Array(ndof);
    if (params.prevU && params.prevU.length === ndof) {
      for (let i = 0; i < ndof; i++) u[i] = fixedMask[i] ? 0 : params.prevU[i];
    }

    const r = new Float64Array(ndof);
    const z = new Float64Array(ndof);
    const p = new Float64Array(ndof);
    const Ap = new Float64Array(ndof);

    let fNormSq = 0;
    for (let i = 0; i < ndof; i++) {
      if (!fixedMask[i]) fNormSq += F[i] * F[i];
    }
    const fNorm = Math.sqrt(fNormSq) || 1.0;

    // Initial residual r = F - K * u
    applyK(nelx, nely, xPhys, penal, E0, Emin, K0, fixedMask, u, Ap, passiveVoid, elemDofs, elemE);
    let rNormSq = 0;
    let rz = 0;
    for (let i = 0; i < ndof; i++) {
      if (fixedMask[i]) {
        r[i] = 0; z[i] = 0; p[i] = 0;
      } else {
        const ri = F[i] - Ap[i];
        r[i] = ri;
        rNormSq += ri * ri;
        const zi = ri * invDiag[i];
        z[i] = zi;
        p[i] = zi;
        rz += ri * zi;
      }
    }

    let iter = 0;
    let relRes = Math.sqrt(rNormSq) / fNorm;
    let usedDirect = false;

    while (relRes > tol && iter < maxIter && rz > 1e-30) {
      applyK(nelx, nely, xPhys, penal, E0, Emin, K0, fixedMask, p, Ap, passiveVoid, elemDofs, elemE);
      let pAp = 0;
      for (let i = 0; i < ndof; i++) pAp += p[i] * Ap[i];
      if (pAp <= 1e-30) break;
      const alpha = rz / pAp;

      rNormSq = 0;
      let rzNew = 0;
      for (let i = 0; i < ndof; i++) {
        if (fixedMask[i]) continue;
        u[i] += alpha * p[i];
        const ri = r[i] - alpha * Ap[i];
        r[i] = ri;
        rNormSq += ri * ri;
        const zi = ri * invDiag[i];
        z[i] = zi;
        rzNew += ri * zi;
      }

      iter++;
      relRes = Math.sqrt(rNormSq) / fNorm;
      if (relRes <= tol) break;

      const beta = rzNew / rz;
      for (let i = 0; i < ndof; i++) {
        if (!fixedMask[i]) p[i] = z[i] + beta * p[i];
      }
      rz = rzNew;
    }

    // If high-contrast SIMP prevented PCG from reaching tol within maxIter,
    // refine cleanly via exact banded Cholesky factorization.
    if (relRes > tol && !params.pcgOnly) {
      const uExact = solveFEBandedDirect(
        nelx, nely, elemE, K0, fixedMask, F, passiveVoid,
        params.cmElemDofs, params.rmToCm, params.cmFixed
      );
      u.set(uExact);
      applyK(nelx, nely, xPhys, penal, E0, Emin, K0, fixedMask, u, Ap, passiveVoid, elemDofs, elemE);
      let resSq = 0;
      for (let i = 0; i < ndof; i++) {
        if (!fixedMask[i]) {
          const d = F[i] - Ap[i];
          resSq += d * d;
        }
      }
      relRes = Math.sqrt(resSq) / fNorm;
      usedDirect = true;
    }

    return { u, iter, relRes, usedDirect };
  }

  /* Exact dense Gaussian elimination with partial pivoting (for verify.mjs cross-check) */
  function solveFEDenseExact(params) {
    const nelx = params.nelx;
    const nely = params.nely;
    const xPhys = params.xPhys;
    const penal = params.penal !== undefined ? params.penal : 3.0;
    const E0 = params.E0 !== undefined ? params.E0 : DEFAULT_E0;
    const Emin = params.Emin !== undefined ? params.Emin : DEFAULT_EMIN;
    const K0 = params.K0 || elementStiffnessQ4(E0, DEFAULT_NU);
    const fixedMask = params.fixedMask;
    const F = params.F;
    const passiveVoid = params.passiveVoid || null;
    const elemDofs = params.elemDofs || buildElemDofs(nelx, nely);

    const ndof = F.length;
    const freeIdx = [];
    const dofToFree = new Int32Array(ndof).fill(-1);
    for (let i = 0; i < ndof; i++) {
      if (!fixedMask[i]) {
        dofToFree[i] = freeIdx.length;
        freeIdx.push(i);
      }
    }
    const n = freeIdx.length;
    const A = new Float64Array(n * n);
    const b = new Float64Array(n);
    for (let i = 0; i < n; i++) b[i] = F[freeIdx[i]];

    const nelem = nelx * nely;
    const elemE = computeElementStiffnesses(xPhys, penal, E0, Emin, passiveVoid, new Float64Array(nelem));
    for (let e = 0; e < nelem; e++) {
      const Ee = elemE[e];
      if (Ee === 0) continue;
      const base = e * 8;
      for (let r = 0; r < 8; r++) {
        const fr = dofToFree[elemDofs[base + r]];
        if (fr < 0) continue;
        const rowOff = fr * n;
        const kOff = r * 8;
        for (let c = 0; c < 8; c++) {
          const fc = dofToFree[elemDofs[base + c]];
          if (fc < 0) continue;
          A[rowOff + fc] += Ee * K0[kOff + c];
        }
      }
    }

    // Gaussian elimination with partial pivoting
    for (let k = 0; k < n; k++) {
      let maxRow = k;
      let maxVal = Math.abs(A[k * n + k]);
      for (let i = k + 1; i < n; i++) {
        const v = Math.abs(A[i * n + k]);
        if (v > maxVal) {
          maxVal = v;
          maxRow = i;
        }
      }
      if (maxRow !== k) {
        for (let j = k; j < n; j++) {
          const tmp = A[k * n + j];
          A[k * n + j] = A[maxRow * n + j];
          A[maxRow * n + j] = tmp;
        }
        const tb = b[k];
        b[k] = b[maxRow];
        b[maxRow] = tb;
      }
      const piv = A[k * n + k];
      for (let i = k + 1; i < n; i++) {
        const factor = A[i * n + k] / piv;
        if (factor === 0) continue;
        A[i * n + k] = 0;
        const iOff = i * n;
        const kOff = k * n;
        for (let j = k + 1; j < n; j++) {
          A[iOff + j] -= factor * A[kOff + j];
        }
        b[i] -= factor * b[k];
      }
    }

    const xFree = new Float64Array(n);
    for (let i = n - 1; i >= 0; i--) {
      let sum = b[i];
      const iOff = i * n;
      for (let j = i + 1; j < n; j++) sum -= A[iOff + j] * xFree[j];
      xFree[i] = sum / A[iOff + i];
    }

    const u = new Float64Array(ndof);
    for (let i = 0; i < n; i++) u[freeIdx[i]] = xFree[i];
    return u;
  }

  /* ------------------------------------------------------------------------
     4. DfM Projection & Adjoint Sensitivity Backpropagation
     ------------------------------------------------------------------------ */
  /* Pool Adjacent Violators Algorithm (PAVA): exact isotonic projection
     for monotone non-decreasing sensitivity ordering along a mold-pull column. */
  function pavaNonDecreasing(arr) {
    const n = arr.length;
    const blocks = [];
    for (let i = 0; i < n; i++) {
      blocks.push({ sum: arr[i], cnt: 1, start: i, end: i });
      while (blocks.length >= 2) {
        const b2 = blocks[blocks.length - 1];
        const b1 = blocks[blocks.length - 2];
        if (b1.sum / b1.cnt > b2.sum / b2.cnt) {
          b1.sum += b2.sum;
          b1.cnt += b2.cnt;
          b1.end = b2.end;
          blocks.pop();
        } else {
          break;
        }
      }
    }
    const res = new Float64Array(n);
    for (let b = 0; b < blocks.length; b++) {
      const blk = blocks[b];
      const avg = blk.sum / blk.cnt;
      for (let i = blk.start; i <= blk.end; i++) res[i] = avg;
    }
    return res;
  }

  function projectDfM(xCand, mode, nelx, nely, passiveSolid, passiveVoid, out) {
    const nelem = nelx * nely;
    const y = out || new Float64Array(nelem);

    for (let e = 0; e < nelem; e++) {
      if (passiveVoid && passiveVoid[e]) {
        y[e] = 0;
      } else if (passiveSolid && passiveSolid[e]) {
        y[e] = 1;
      } else {
        y[e] = xCand[e];
      }
    }

    if (mode === 'dfam_overhang') {
      for (let ey = nely - 2; ey >= 0; ey--) {
        const row = ey * nelx;
        const nextRow = (ey + 1) * nelx;
        for (let ex = 0; ex < nelx; ex++) {
          const e = row + ex;
          if (passiveVoid && passiveVoid[e]) { y[e] = 0; continue; }
          let sup = 0;
          if (ex > 0 && (!passiveVoid || !passiveVoid[nextRow + ex - 1])) {
            const v = y[nextRow + ex - 1];
            if (v > sup) sup = v;
          }
          if (!passiveVoid || !passiveVoid[nextRow + ex]) {
            const v = y[nextRow + ex];
            if (v > sup) sup = v;
          }
          if (ex < nelx - 1 && (!passiveVoid || !passiveVoid[nextRow + ex + 1])) {
            const v = y[nextRow + ex + 1];
            if (v > sup) sup = v;
          }
          if (y[e] > sup) y[e] = sup;
        }
      }
    } else if (mode === 'cast_single') {
      for (let ey = nely - 2; ey >= 0; ey--) {
        const row = ey * nelx;
        const nextRow = (ey + 1) * nelx;
        for (let ex = 0; ex < nelx; ex++) {
          const e = row + ex;
          if (passiveVoid && passiveVoid[e]) { y[e] = 0; continue; }
          const below = nextRow + ex;
          if (!passiveVoid || !passiveVoid[below]) {
            if (y[e] > y[below]) y[e] = y[below];
          }
        }
      }
    } else if (mode === 'cast_split') {
      const mid = Math.floor(nely / 2);
      for (let ex = 0; ex < nelx; ex++) {
        // Upward from mid - 1 to 0
        for (let ey = mid - 1; ey >= 0; ey--) {
          const e = ey * nelx + ex;
          const below = (ey + 1) * nelx + ex;
          if (passiveVoid && passiveVoid[e]) { y[e] = 0; continue; }
          if (!passiveVoid || !passiveVoid[below]) {
            if (y[e] > y[below]) y[e] = y[below];
          }
        }
        // Downward from mid + 1 to nely - 1
        for (let ey = mid + 1; ey < nely; ey++) {
          const e = ey * nelx + ex;
          const above = (ey - 1) * nelx + ex;
          if (passiveVoid && passiveVoid[e]) { y[e] = 0; continue; }
          if (!passiveVoid || !passiveVoid[above]) {
            if (y[e] > y[above]) y[e] = y[above];
          }
        }
      }
    } else if (mode === 'extrude_sym') {
      const half = Math.floor(nely / 2);
      for (let ey = 0; ey < half; ey++) {
        const mirrorY = nely - 1 - ey;
        for (let ex = 0; ex < nelx; ex++) {
          const e1 = ey * nelx + ex;
          const e2 = mirrorY * nelx + ex;
          const v1 = passiveVoid && passiveVoid[e1];
          const v2 = passiveVoid && passiveVoid[e2];
          if (!v1 && !v2) {
            const avg = 0.5 * (y[e1] + y[e2]);
            y[e1] = avg;
            y[e2] = avg;
          }
        }
      }
    }

    return y;
  }

  /* DfM-consistent sensitivity pooling:
     - cast_single / cast_split: exact PAVA isotonic pooling along draw direction
     - dfam_overhang: 45-degree downward support-cone pooling
     - extrude_sym: horizontal mirror averaging */
  function poolDfMSensitivity(dcn, xPhys, mode, nelx, nely, passiveVoid) {
    const nelem = nelx * nely;
    const sens = new Float64Array(nelem);
    for (let e = 0; e < nelem; e++) {
      sens[e] = (passiveVoid && passiveVoid[e]) ? 0 : Math.max(0, -dcn[e]);
    }

    if (mode === 'unconstrained') return sens;

    if (mode === 'extrude_sym') {
      const half = Math.floor(nely / 2);
      for (let ey = 0; ey < half; ey++) {
        const mirrorY = nely - 1 - ey;
        for (let ex = 0; ex < nelx; ex++) {
          const e1 = ey * nelx + ex;
          const e2 = mirrorY * nelx + ex;
          const v1 = passiveVoid && passiveVoid[e1];
          const v2 = passiveVoid && passiveVoid[e2];
          if (!v1 && !v2) {
            const avg = 0.5 * (sens[e1] + sens[e2]);
            sens[e1] = avg;
            sens[e2] = avg;
          }
        }
      }
      return sens;
    }

    if (mode === 'cast_single') {
      for (let ex = 0; ex < nelx; ex++) {
        let ey = 0;
        while (ey < nely) {
          if (passiveVoid && passiveVoid[ey * nelx + ex]) { ey++; continue; }
          const start = ey;
          const vals = [];
          while (ey < nely && (!passiveVoid || !passiveVoid[ey * nelx + ex])) {
            vals.push(sens[ey * nelx + ex]);
            ey++;
          }
          const pooled = pavaNonDecreasing(vals);
          for (let k = 0; k < pooled.length; k++) sens[(start + k) * nelx + ex] = pooled[k];
        }
      }
      return sens;
    }

    if (mode === 'cast_split') {
      const mid = Math.floor(nely / 2);
      const orig = new Float64Array(sens);
      for (let ex = 0; ex < nelx; ex++) {
        let topMidVal = orig[mid * nelx + ex];
        let botMidVal = orig[mid * nelx + ex];
        let hasTopMid = false;
        let hasBotMid = false;

        // Top half [0..mid]: non-decreasing downward toward parting plane mid
        let ey = 0;
        while (ey <= mid) {
          if (passiveVoid && passiveVoid[ey * nelx + ex]) { ey++; continue; }
          const start = ey;
          const vals = [];
          while (ey <= mid && (!passiveVoid || !passiveVoid[ey * nelx + ex])) {
            vals.push(orig[ey * nelx + ex]);
            ey++;
          }
          const pooled = pavaNonDecreasing(vals);
          for (let k = 0; k < pooled.length; k++) {
            const row = start + k;
            if (row === mid) { topMidVal = pooled[k]; hasTopMid = true; }
            else sens[row * nelx + ex] = pooled[k];
          }
        }

        // Bottom half [nely-1..mid]: non-decreasing upward toward parting plane mid
        let ey2 = nely - 1;
        while (ey2 >= mid) {
          if (passiveVoid && passiveVoid[ey2 * nelx + ex]) { ey2--; continue; }
          const end = ey2;
          const vals = [];
          while (ey2 >= mid && (!passiveVoid || !passiveVoid[ey2 * nelx + ex])) {
            vals.push(orig[ey2 * nelx + ex]);
            ey2--;
          }
          const pooled = pavaNonDecreasing(vals);
          for (let k = 0; k < pooled.length; k++) {
            const row = end - k;
            if (row === mid) { botMidVal = pooled[k]; hasBotMid = true; }
            else sens[row * nelx + ex] = pooled[k];
          }
        }

        const em = mid * nelx + ex;
        if (!passiveVoid || !passiveVoid[em]) {
          if (hasTopMid && hasBotMid) sens[em] = 0.5 * (topMidVal + botMidVal);
          else if (hasTopMid) sens[em] = topMidVal;
          else if (hasBotMid) sens[em] = botMidVal;
        }
      }
      return sens;
    }

    if (mode === 'dfam_overhang') {
      // Multi-pass 2D-PAVA support-cone relaxation (top-down):
      // Equilibrates sensitivity density between each cell and its strongest
      // 45-degree support neighbor below so tension chords and supporting struts
      // grow monotonically together with zero >45-deg overhangs.
      const rWork = new Float64Array(sens);
      for (let pass = 0; pass < 4; pass++) {
        for (let ey = 0; ey < nely - 1; ey++) {
          const row = ey * nelx;
          const nextRow = (ey + 1) * nelx;
          for (let ex = 0; ex < nelx; ex++) {
            const e = row + ex;
            if (passiveVoid && passiveVoid[e]) continue;
            let bestNb = -1;
            let bestScore = -1;
            let bestX = -1;
            for (let dx = -1; dx <= 1; dx++) {
              const nx = ex + dx;
              if (nx < 0 || nx >= nelx) continue;
              const nb = nextRow + nx;
              if (passiveVoid && passiveVoid[nb]) continue;
              if (xPhys[nb] > bestX) bestX = xPhys[nb];
              const score = xPhys[nb] * 2.0 + Math.log(1.0 + rWork[nb] * 100.0) * 0.25;
              if (score > bestScore) {
                bestScore = score;
                bestNb = nb;
              }
            }
            if (bestNb < 0) continue;
            if (rWork[e] > rWork[bestNb] && xPhys[e] >= bestX - 0.15) {
              const avg = 0.5 * (rWork[e] + rWork[bestNb]);
              rWork[e] = avg;
              rWork[bestNb] = avg;
            }
          }
        }
      }
      for (let e = 0; e < nelem; e++) {
        if (!passiveVoid || !passiveVoid[e]) sens[e] = rWork[e];
      }
      return sens;
    }

    return sens;
  }

  /* ------------------------------------------------------------------------
     5. Sensitivity Filter & Optimality Criteria Stepper
     ------------------------------------------------------------------------ */
  function sensitivityFilter(nelx, nely, rmin, xPhys, dc, passiveVoid) {
    const nelem = nelx * nely;
    const dcn = new Float64Array(nelem);
    const rCeil = Math.ceil(rmin);
    const gamma = 1e-3;

    for (let ey = 0; ey < nely; ey++) {
      const yMin = Math.max(0, ey - rCeil);
      const yMax = Math.min(nely - 1, ey + rCeil);
      for (let ex = 0; ex < nelx; ex++) {
        const e = ey * nelx + ex;
        if (passiveVoid && passiveVoid[e]) {
          dcn[e] = 0;
          continue;
        }
        const xMin = Math.max(0, ex - rCeil);
        const xMax = Math.min(nelx - 1, ex + rCeil);
        let sumW = 0;
        let sumVal = 0;
        for (let ny = yMin; ny <= yMax; ny++) {
          const dy = ny - ey;
          const rowOff = ny * nelx;
          for (let nx = xMin; nx <= xMax; nx++) {
            const f = rowOff + nx;
            if (passiveVoid && passiveVoid[f]) continue;
            const dist = Math.hypot(nx - ex, dy);
            const w = rmin - dist;
            if (w > 0) {
              sumW += w;
              sumVal += w * xPhys[f] * dc[f];
            }
          }
        }
        dcn[e] = sumW > 0 ? sumVal / (Math.max(gamma, xPhys[e]) * sumW) : dc[e];
      }
    }
    return dcn;
  }

  function evaluateComplianceAndEnergy(mesh, xPhys, u, penal, E0, Emin, K0, sensPenal) {
    const nelem = mesh.nelem;
    const dofs = mesh.elemDofs;
    const pv = mesh.passiveVoid;
    const dE = E0 - Emin;
    const pDc = sensPenal !== undefined ? sensPenal : penal;
    const ce = new Float64Array(nelem);
    const dc = new Float64Array(nelem);
    const energy = new Float64Array(nelem);
    let compliance = 0;

    for (let e = 0; e < nelem; e++) {
      if (pv && pv[e]) continue;
      const b = e * 8;
      const u0 = u[dofs[b]],     u1 = u[dofs[b + 1]], u2 = u[dofs[b + 2]], u3 = u[dofs[b + 3]];
      const u4 = u[dofs[b + 4]], u5 = u[dofs[b + 5]], u6 = u[dofs[b + 6]], u7 = u[dofs[b + 7]];

      const ku0 = K0[0] * u0 + K0[1] * u1 + K0[2] * u2 + K0[3] * u3 + K0[4] * u4 + K0[5] * u5 + K0[6] * u6 + K0[7] * u7;
      const ku1 = K0[8] * u0 + K0[9] * u1 + K0[10] * u2 + K0[11] * u3 + K0[12] * u4 + K0[13] * u5 + K0[14] * u6 + K0[15] * u7;
      const ku2 = K0[16] * u0 + K0[17] * u1 + K0[18] * u2 + K0[19] * u3 + K0[20] * u4 + K0[21] * u5 + K0[22] * u6 + K0[23] * u7;
      const ku3 = K0[24] * u0 + K0[25] * u1 + K0[26] * u2 + K0[27] * u3 + K0[28] * u4 + K0[29] * u5 + K0[30] * u6 + K0[31] * u7;
      const ku4 = K0[32] * u0 + K0[33] * u1 + K0[34] * u2 + K0[35] * u3 + K0[36] * u4 + K0[37] * u5 + K0[38] * u6 + K0[39] * u7;
      const ku5 = K0[40] * u0 + K0[41] * u1 + K0[42] * u2 + K0[43] * u3 + K0[44] * u4 + K0[45] * u5 + K0[46] * u6 + K0[47] * u7;
      const ku6 = K0[48] * u0 + K0[49] * u1 + K0[50] * u2 + K0[51] * u3 + K0[52] * u4 + K0[53] * u5 + K0[54] * u6 + K0[55] * u7;
      const ku7 = K0[56] * u0 + K0[57] * u1 + K0[58] * u2 + K0[59] * u3 + K0[60] * u4 + K0[61] * u5 + K0[62] * u6 + K0[63] * u7;

      const uKu = u0 * ku0 + u1 * ku1 + u2 * ku2 + u3 * ku3 + u4 * ku4 + u5 * ku5 + u6 * ku6 + u7 * ku7;
      const xv = xPhys[e];
      const Ee = Emin + Math.pow(xv, penal) * dE;
      ce[e] = uKu;
      energy[e] = Ee * uKu;
      compliance += energy[e];
      dc[e] = -pDc * Math.pow(xv, pDc - 1) * dE * uKu;
    }

    return { compliance, ce, dc, energy };
  }

  function computeVolAndGray(xPhys, passiveVoid, activeCount) {
    let sum = 0;
    let graySum = 0;
    for (let e = 0; e < xPhys.length; e++) {
      if (passiveVoid && passiveVoid[e]) continue;
      const v = xPhys[e];
      sum += v;
      graySum += 4 * v * (1 - v);
    }
    return {
      volFrac: sum / activeCount,
      grayFrac: graySum / activeCount
    };
  }

  function createSimState(cfg) {
    const presetId = (cfg && cfg.preset) || 'cantilever';
    const preset = PRESETS[presetId] || PRESETS.cantilever;
    const mode = (cfg && cfg.mode) || 'unconstrained';
    const volfrac = cfg && cfg.volfrac !== undefined ? cfg.volfrac : preset.volfrac;
    const penal = cfg && cfg.penal !== undefined ? cfg.penal : preset.penal;
    const rmin = cfg && cfg.rmin !== undefined ? cfg.rmin : preset.rmin;
    const keepOuts = cfg && cfg.keepOuts !== undefined ? Boolean(cfg.keepOuts) : Boolean(preset.keepOuts);
    const E0 = DEFAULT_E0;
    const Emin = DEFAULT_EMIN;
    const nu = DEFAULT_NU;

    const mesh = buildPresetMesh(presetId, keepOuts);
    const K0 = elementStiffnessQ4(E0, nu);

    // Reference compliance for solid design domain (x = 1 on all active elements)
    const xSolid = new Float64Array(mesh.nelem);
    for (let e = 0; e < mesh.nelem; e++) xSolid[e] = mesh.passiveVoid[e] ? 0 : 1;
    const solidFe = solveFE({
      nelx: mesh.nelx,
      nely: mesh.nely,
      xPhys: xSolid,
      penal: 1.0,
      E0,
      Emin,
      K0,
      fixedMask: mesh.fixedMask,
      F: mesh.F,
      passiveVoid: mesh.passiveVoid,
      elemDofs: mesh.elemDofs,
      cmElemDofs: mesh.cmElemDofs,
      rmToCm: mesh.rmToCm,
      cmFixed: mesh.cmFixed,
      tol: 1e-7,
      maxIter: 100
    });
    const solidEval = evaluateComplianceAndEnergy(mesh, xSolid, solidFe.u, 1.0, E0, Emin, K0);

    // Initialize feasible density field matching target volfrac
    // Draft-biased start for casting/overhang modes breaks the p = 3 flat-column saddle point
    const xDesign = new Float64Array(mesh.nelem);
    const xPhys = new Float64Array(mesh.nelem);
    const xTmp = new Float64Array(mesh.nelem);
    const midY = Math.floor(mesh.nely / 2);
    let lo = X_MIN;
    let hi = 2.5;
    for (let k = 0; k < 34; k++) {
      const s = 0.5 * (lo + hi);
      for (let ey = 0; ey < mesh.nely; ey++) {
        let bias = 1.0;
        if (mode === 'cast_single') {
          bias = 0.25 + 1.50 * (ey / Math.max(1, mesh.nely - 1));
        } else if (mode === 'cast_split') {
          bias = 1.55 - 1.20 * (Math.abs(ey - midY) / Math.max(1, midY));
        } else if (mode === 'dfam_overhang') {
          bias = 0.72 + 0.56 * (ey / Math.max(1, mesh.nely - 1));
        }
        const rowOff = ey * mesh.nelx;
        for (let ex = 0; ex < mesh.nelx; ex++) {
          const e = rowOff + ex;
          if (mesh.passiveVoid[e]) xTmp[e] = 0;
          else if (mesh.passiveSolid[e]) xTmp[e] = 1;
          else xTmp[e] = Math.max(X_MIN, Math.min(1.0, s * bias));
        }
      }
      projectDfM(xTmp, mode, mesh.nelx, mesh.nely, mesh.passiveSolid, mesh.passiveVoid, xPhys);
      const vf = computeVolAndGray(xPhys, mesh.passiveVoid, mesh.activeCount).volFrac;
      if (vf > volfrac) hi = s; else lo = s;
    }
    xDesign.set(xPhys);

    // Evaluate initial FEA state (iter 0)
    const initFe = solveFE({
      nelx: mesh.nelx,
      nely: mesh.nely,
      xPhys,
      penal,
      E0,
      Emin,
      K0,
      fixedMask: mesh.fixedMask,
      F: mesh.F,
      passiveVoid: mesh.passiveVoid,
      elemDofs: mesh.elemDofs,
      cmElemDofs: mesh.cmElemDofs,
      rmToCm: mesh.rmToCm,
      cmFixed: mesh.cmFixed,
      tol: 1e-6,
      maxIter: 100
    });
    const initEval = evaluateComplianceAndEnergy(mesh, xPhys, initFe.u, penal, E0, Emin, K0);
    const stats0 = computeVolAndGray(xPhys, mesh.passiveVoid, mesh.activeCount);

    const state = {
      config: { preset: preset.id, mode, volfrac, penal, rmin, keepOuts },
      mesh,
      K0,
      E0,
      Emin,
      nu,
      iter: 0,
      xDesign,
      xPhys,
      u: initFe.u,
      ce: initEval.ce,
      energy: initEval.energy,
      compliance: initEval.compliance,
      solidCompliance: solidEval.compliance,
      volFrac: stats0.volFrac,
      grayFrac: stats0.grayFrac,
      maxChange: 1.0,
      lastFeIters: initFe.iter,
      lastRelRes: initFe.relRes,
      history: [{
        iter: 0,
        compliance: initEval.compliance,
        ratio: initEval.compliance / solidEval.compliance,
        volFrac: stats0.volFrac,
        grayFrac: stats0.grayFrac,
        maxChange: 1.0
      }],
      audit: auditDfM(mesh.nelx, mesh.nely, xPhys, mesh.passiveVoid, 0.5)
    };
    return state;
  }

  function stepOptimizer(state) {
    const { mesh, K0, E0, Emin } = state;
    const { mode, volfrac, penal, rmin } = state.config;
    const nelem = mesh.nelem;

    // 1. Evaluate current sensitivities (sharpened sensitivity exponent for casting breaks p=3 bending degeneracy)
    const sensPenal = (mode === 'cast_single' || mode === 'cast_split')
      ? penal + 1.4
      : penal;
    const curEval = evaluateComplianceAndEnergy(mesh, state.xPhys, state.u, penal, E0, Emin, K0, sensPenal);
    const dcn = sensitivityFilter(mesh.nelx, mesh.nely, rmin, state.xPhys, curEval.dc, mesh.passiveVoid);
    const sens = poolDfMSensitivity(dcn, state.xPhys, mode, mesh.nelx, mesh.nely, mesh.passiveVoid);

    // 2. Optimality Criteria (OC) bisection with embedded DfM projection
    const isCast = mode === 'cast_single' || mode === 'cast_split';
    const move = isCast ? 0.22 : 0.20;
    const damp = isCast ? 0.62 : 0.50;
    const xCand = new Float64Array(nelem);
    const xCandPhys = new Float64Array(nelem);

    let l1 = 0.0;
    let l2 = 1e9;
    let lmid = 1.0;

    // Expand upper bound if needed
    for (let expand = 0; expand < 12; expand++) {
      for (let e = 0; e < nelem; e++) {
        if (mesh.passiveVoid[e]) { xCand[e] = 0; continue; }
        if (mesh.passiveSolid[e]) { xCand[e] = 1; continue; }
        const xe = state.xPhys[e];
        const Be = Math.pow(sens[e] / l2, damp);
        xCand[e] = Math.max(X_MIN, Math.max(xe - move, Math.min(1.0, Math.min(xe + move, xe * Be))));
      }
      projectDfM(xCand, mode, mesh.nelx, mesh.nely, mesh.passiveSolid, mesh.passiveVoid, xCandPhys);
      const vfHi = computeVolAndGray(xCandPhys, mesh.passiveVoid, mesh.activeCount).volFrac;
      if (vfHi <= volfrac) break;
      l2 *= 10.0;
    }

    for (let it = 0; it < 50; it++) {
      if ((l2 - l1) / (l1 + l2 + 1e-30) < 1e-5) break;
      lmid = 0.5 * (l1 + l2);
      for (let e = 0; e < nelem; e++) {
        if (mesh.passiveVoid[e]) { xCand[e] = 0; continue; }
        if (mesh.passiveSolid[e]) { xCand[e] = 1; continue; }
        const xe = state.xPhys[e];
        const Be = Math.pow(sens[e] / lmid, damp);
        xCand[e] = Math.max(X_MIN, Math.max(xe - move, Math.min(1.0, Math.min(xe + move, xe * Be))));
      }
      projectDfM(xCand, mode, mesh.nelx, mesh.nely, mesh.passiveSolid, mesh.passiveVoid, xCandPhys);
      const vf = computeVolAndGray(xCandPhys, mesh.passiveVoid, mesh.activeCount).volFrac;
      if (vf > volfrac) l1 = lmid; else l2 = lmid;
    }

    // Track max density change
    let maxChange = 0;
    for (let e = 0; e < nelem; e++) {
      if (mesh.passiveVoid[e]) continue;
      const d = Math.abs(xCandPhys[e] - state.xPhys[e]);
      if (d > maxChange) maxChange = d;
    }

    state.xDesign.set(xCand);
    state.xPhys.set(xCandPhys);

    // 3. Solve FEA on updated xPhys (warm-started from previous u)
    const fe = solveFE({
      nelx: mesh.nelx,
      nely: mesh.nely,
      xPhys: state.xPhys,
      penal,
      E0,
      Emin,
      K0,
      fixedMask: mesh.fixedMask,
      F: mesh.F,
      passiveVoid: mesh.passiveVoid,
      elemDofs: mesh.elemDofs,
      cmElemDofs: mesh.cmElemDofs,
      rmToCm: mesh.rmToCm,
      cmFixed: mesh.cmFixed,
      prevU: state.u,
      tol: 1e-6,
      maxIter: 60
    });
    const nextEval = evaluateComplianceAndEnergy(mesh, state.xPhys, fe.u, penal, E0, Emin, K0);
    const stats = computeVolAndGray(state.xPhys, mesh.passiveVoid, mesh.activeCount);

    state.iter += 1;
    state.u = fe.u;
    state.ce = nextEval.ce;
    state.energy = nextEval.energy;
    state.compliance = nextEval.compliance;
    state.volFrac = stats.volFrac;
    state.grayFrac = stats.grayFrac;
    state.maxChange = maxChange;
    state.lastFeIters = fe.iter;
    state.lastRelRes = fe.relRes;
    state.audit = auditDfM(mesh.nelx, mesh.nely, state.xPhys, mesh.passiveVoid, 0.5);
    state.history.push({
      iter: state.iter,
      compliance: state.compliance,
      ratio: state.compliance / state.solidCompliance,
      volFrac: state.volFrac,
      grayFrac: state.grayFrac,
      maxChange
    });

    return state;
  }

  function runOptimizer(cfg, steps) {
    const nSteps = steps !== undefined ? steps : 30;
    const state = createSimState(cfg);
    for (let i = 0; i < nSteps; i++) {
      stepOptimizer(state);
    }
    return state;
  }

  /* ------------------------------------------------------------------------
     6. Quantitative DfM Audit (Voids, Single-Pull, Split-Mold, 45° Overhang)
     ------------------------------------------------------------------------ */
  function auditDfM(nelx, nely, x, passiveVoid, thresh) {
    const t = thresh !== undefined ? thresh : 0.5;
    const nelem = nelx * nely;
    const solid = new Uint8Array(nelem);
    let activeCount = 0;
    let sumX = 0;
    let graySum = 0;
    let solidCount = 0;

    for (let e = 0; e < nelem; e++) {
      if (passiveVoid && passiveVoid[e]) {
        solid[e] = 0;
        continue;
      }
      activeCount++;
      const v = x[e];
      sumX += v;
      graySum += 4 * v * (1 - v);
      if (v >= t) {
        solid[e] = 1;
        solidCount++;
      }
    }

    // 1. Enclosed internal voids via 4-connected BFS from exterior boundary air cells
    const visited = new Uint8Array(nelem);
    const queue = new Int32Array(nelem);
    let qHead = 0;
    let qTail = 0;

    function tryEnqueue(ex, ey) {
      const e = ey * nelx + ex;
      if (!visited[e] && !solid[e]) {
        visited[e] = 1;
        queue[qTail++] = e;
      }
    }
    for (let ex = 0; ex < nelx; ex++) {
      tryEnqueue(ex, 0);
      tryEnqueue(ex, nely - 1);
    }
    for (let ey = 1; ey < nely - 1; ey++) {
      tryEnqueue(0, ey);
      tryEnqueue(nelx - 1, ey);
    }
    while (qHead < qTail) {
      const cur = queue[qHead++];
      const ey = Math.floor(cur / nelx);
      const ex = cur - ey * nelx;
      if (ex > 0) tryEnqueue(ex - 1, ey);
      if (ex < nelx - 1) tryEnqueue(ex + 1, ey);
      if (ey > 0) tryEnqueue(ex, ey - 1);
      if (ey < nely - 1) tryEnqueue(ex, ey + 1);
    }
    let internalVoids = 0;
    for (let e = 0; e < nelem; e++) {
      if ((!passiveVoid || !passiveVoid[e]) && !solid[e] && !visited[e]) {
        internalVoids++;
      }
    }

    // 2. Single-pull cast undercuts (mold draws upward; solid above active air)
    let singlePullUndercuts = 0;
    for (let ey = 0; ey < nely - 1; ey++) {
      const row = ey * nelx;
      const nextRow = (ey + 1) * nelx;
      for (let ex = 0; ex < nelx; ex++) {
        const e = row + ex;
        const below = nextRow + ex;
        if (solid[e] && (!passiveVoid || !passiveVoid[below]) && !solid[below]) {
          singlePullUndercuts++;
        }
      }
    }

    // 3. Split-mold undercuts (parting line at mid = floor(nely / 2))
    const mid = Math.floor(nely / 2);
    let splitPullUndercuts = 0;
    for (let ex = 0; ex < nelx; ex++) {
      for (let ey = 0; ey < mid; ey++) {
        const e = ey * nelx + ex;
        const below = (ey + 1) * nelx + ex;
        if (solid[e] && (!passiveVoid || !passiveVoid[below]) && !solid[below]) {
          splitPullUndercuts++;
        }
      }
      for (let ey = mid + 1; ey < nely; ey++) {
        const e = ey * nelx + ex;
        const above = (ey - 1) * nelx + ex;
        if (solid[e] && (!passiveVoid || !passiveVoid[above]) && !solid[above]) {
          splitPullUndercuts++;
        }
      }
    }

    // 4. 45-degree AM overhang violations (solid cell with zero solid in 3 neighbors below)
    let overhangViolations = 0;
    for (let ey = 0; ey < nely - 1; ey++) {
      const row = ey * nelx;
      const nextRow = (ey + 1) * nelx;
      for (let ex = 0; ex < nelx; ex++) {
        if (!solid[row + ex]) continue;
        const left = ex > 0 && solid[nextRow + ex - 1];
        const center = solid[nextRow + ex];
        const right = ex < nelx - 1 && solid[nextRow + ex + 1];
        if (!left && !center && !right) overhangViolations++;
      }
    }

    const volFrac = activeCount > 0 ? sumX / activeCount : 0;
    return {
      internalVoids,
      singlePullUndercuts,
      splitPullUndercuts,
      overhangViolations,
      massSavedPct: (1 - volFrac) * 100,
      volFrac,
      solidFrac: activeCount > 0 ? solidCount / activeCount : 0,
      grayFrac: activeCount > 0 ? graySum / activeCount : 0
    };
  }

  /* ------------------------------------------------------------------------
     7. Marching-Squares Iso-Contour Extraction (Watertight with Datum Borders)
     ------------------------------------------------------------------------ */
  function extractIsoContours(nelx, nely, x, iso, passiveVoid) {
    const level = iso !== undefined ? iso : 0.5;
    const nnx = nelx + 1;
    const nny = nely + 1;
    const nodal = new Float64Array(nnx * nny);
    const pv = passiveVoid || null;

    // Average active elements touching each mesh vertex
    for (let ny = 0; ny <= nely; ny++) {
      for (let nx = 0; nx <= nelx; nx++) {
        let sum = 0;
        let cnt = 0;
        for (let dy = -1; dy <= 0; dy++) {
          const ey = ny + dy;
          if (ey < 0 || ey >= nely) continue;
          for (let dx = -1; dx <= 0; dx++) {
            const ex = nx + dx;
            if (ex < 0 || ex >= nelx) continue;
            const e = ey * nelx + ex;
            if (pv && pv[e]) continue;
            sum += x[e];
            cnt++;
          }
        }
        nodal[ny * nnx + nx] = cnt > 0 ? sum / cnt : 0;
      }
    }

    const segs = [];
    const interp = (v0, v1) => {
      const denom = v1 - v0;
      if (Math.abs(denom) < 1e-12) return 0.5;
      return Math.max(0, Math.min(1, (level - v0) / denom));
    };

    const addBorderEdge = (x0, y0, v0, x1, y1, v1) => {
      const a = v0 >= level;
      const b = v1 >= level;
      if (a && b) {
        segs.push([x0, y0, x1, y1]);
      } else if (a && !b) {
        const t = interp(v0, v1);
        segs.push([x0, y0, x0 + t * (x1 - x0), y0 + t * (y1 - y0)]);
      } else if (!a && b) {
        const t = interp(v0, v1);
        segs.push([x0 + t * (x1 - x0), y0 + t * (y1 - y0), x1, y1]);
      }
    };

    const isVoid = (ex, ey) => (ex < 0 || ex >= nelx || ey < 0 || ey >= nely || (pv && pv[ey * nelx + ex]));

    // Standard marching-squares lookup on each active cell
    for (let ey = 0; ey < nely; ey++) {
      for (let ex = 0; ex < nelx; ex++) {
        if (isVoid(ex, ey)) continue;
        const vTL = nodal[ey * nnx + ex];
        const vTR = nodal[ey * nnx + ex + 1];
        const vBR = nodal[(ey + 1) * nnx + ex + 1];
        const vBL = nodal[(ey + 1) * nnx + ex];

        // Emit flush boundary segments where this active cell borders exterior or passiveVoid
        if (isVoid(ex, ey - 1)) addBorderEdge(ex, ey, vTL, ex + 1, ey, vTR);
        if (isVoid(ex, ey + 1)) addBorderEdge(ex, ey + 1, vBL, ex + 1, ey + 1, vBR);
        if (isVoid(ex - 1, ey)) addBorderEdge(ex, ey, vTL, ex, ey + 1, vBL);
        if (isVoid(ex + 1, ey)) addBorderEdge(ex + 1, ey, vTR, ex + 1, ey + 1, vBR);

        const c = (vTL >= level ? 8 : 0) | (vTR >= level ? 4 : 0) | (vBR >= level ? 2 : 0) | (vBL >= level ? 1 : 0);
        if (c === 0 || c === 15) continue;

        const top = [ex + interp(vTL, vTR), ey];
        const right = [ex + 1, ey + interp(vTR, vBR)];
        const bottom = [ex + interp(vBL, vBR), ey + 1];
        const left = [ex, ey + interp(vTL, vBL)];

        const pushSeg = (p, q) => segs.push([p[0], p[1], q[0], q[1]]);
        const avg = 0.25 * (vTL + vTR + vBR + vBL);

        switch (c) {
          case 1: case 14: pushSeg(left, bottom); break;
          case 2: case 13: pushSeg(bottom, right); break;
          case 3: case 12: pushSeg(left, right); break;
          case 4: case 11: pushSeg(top, right); break;
          case 5:
            if (avg >= level) { pushSeg(left, top); pushSeg(bottom, right); }
            else { pushSeg(left, bottom); pushSeg(top, right); }
            break;
          case 6: case 9: pushSeg(top, bottom); break;
          case 7: case 8: pushSeg(left, top); break;
          case 10:
            if (avg >= level) { pushSeg(left, bottom); pushSeg(top, right); }
            else { pushSeg(left, top); pushSeg(bottom, right); }
            break;
        }
      }
    }

    return segs;
  }

  /* ------------------------------------------------------------------------
     8. Print-Ready ISO 128 SVG Export (Strict #000000 / #ffffff Only) & R12 DXF
     ------------------------------------------------------------------------ */
  function exportContourSvg(state) {
    const { mesh, config, audit } = state;
    const segs = extractIsoContours(mesh.nelx, mesh.nely, state.xPhys, 0.5, mesh.passiveVoid);
    const pad = 44;
    const scale = 14;
    const drawW = mesh.nelx * scale;
    const drawH = mesh.nely * scale;
    const w = drawW + pad * 2;
    const h = drawH + pad * 2 + 54;

    const lines = [];
    lines.push(`<?xml version="1.0" encoding="UTF-8"?>`);
    lines.push(`<svg xmlns="http://www.w3.org/2000/svg" width="${w}" height="${h}" viewBox="0 0 ${w} ${h}">`);
    lines.push(`  <rect width="${w}" height="${h}" fill="#ffffff"/>`);
    lines.push(`  <rect x="8" y="8" width="${w - 16}" height="${h - 16}" fill="none" stroke="#000000" stroke-width="1"/>`);

    // Design envelope (ISO 128 dashed phantom line)
    lines.push(`  <rect x="${pad}" y="${pad}" width="${drawW}" height="${drawH}" fill="none" stroke="#000000" stroke-width="0.7" stroke-opacity="0.35" stroke-dasharray="7 4"/>`);

    // Subtle solid infill for visual clarity on print
    for (let ey = 0; ey < mesh.nely; ey++) {
      for (let ex = 0; ex < mesh.nelx; ex++) {
        const e = ey * mesh.nelx + ex;
        if (mesh.passiveVoid[e]) continue;
        const v = state.xPhys[e];
        if (v >= 0.5) {
          const rx = (pad + ex * scale).toFixed(2);
          const ry = (pad + ey * scale).toFixed(2);
          lines.push(`  <rect x="${rx}" y="${ry}" width="${scale}" height="${scale}" fill="#000000" fill-opacity="0.10"/>`);
        }
      }
    }

    // Marching-squares iso-contour path (thick visible outline ISO 128 Type A)
    let pathData = '';
    for (let i = 0; i < segs.length; i++) {
      const s = segs[i];
      const x1 = (pad + s[0] * scale).toFixed(2);
      const y1 = (pad + s[1] * scale).toFixed(2);
      const x2 = (pad + s[2] * scale).toFixed(2);
      const y2 = (pad + s[3] * scale).toFixed(2);
      pathData += `M${x1} ${y1}L${x2} ${y2}`;
    }
    lines.push(`  <path d="${pathData}" fill="none" stroke="#000000" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"/>`);

    // Dimension lines
    const dimY = pad + drawH + 16;
    lines.push(`  <line x1="${pad}" y1="${dimY}" x2="${pad + drawW}" y2="${dimY}" stroke="#000000" stroke-width="0.7" stroke-opacity="0.65"/>`);
    lines.push(`  <text x="${(pad + drawW / 2).toFixed(1)}" y="${dimY - 3}" text-anchor="middle" font-family="Iosevka Charon Mono, ui-monospace, monospace" font-size="10" fill="#000000">${mesh.widthMm} mm × ${mesh.heightMm} mm × ${mesh.thicknessMm} mm</text>`);

    // Title block
    const tbY = h - 44;
    const presetName = (PRESETS[config.preset] && PRESETS[config.preset].name) || config.preset;
    const modeObj = DFM_MODES.find(m => m.id === config.mode);
    const modeName = modeObj ? modeObj.name : config.mode;
    const ratio = (state.compliance / state.solidCompliance).toFixed(2);
    lines.push(`  <line x1="8" y1="${tbY}" x2="${w - 8}" y2="${tbY}" stroke="#000000" stroke-width="0.8"/>`);
    lines.push(`  <text x="16" y="${tbY + 16}" font-family="Iosevka Charon Mono, ui-monospace, monospace" font-size="11" fill="#000000">TOPOLOGY OPTIMIZATION &amp; DFM LAB · ${presetName.toUpperCase()} · ${modeName.toUpperCase()}</text>`);
    lines.push(`  <text x="16" y="${tbY + 31}" font-family="Iosevka Charon Mono, ui-monospace, monospace" font-size="9.5" fill="#000000" fill-opacity="0.80">Vf=${state.volFrac.toFixed(2)}  C/C_solid=${ratio}  Mass Saved=${audit.massSavedPct.toFixed(1)}%  Voids=${audit.internalVoids}  Undercuts(1P/2P)=${audit.singlePullUndercuts}/${audit.splitPullUndercuts}  Overhangs=${audit.overhangViolations}</text>`);
    lines.push(`</svg>`);
    return lines.join('\n');
  }

  function exportContourDxf(state) {
    const { mesh } = state;
    const segs = extractIsoContours(mesh.nelx, mesh.nely, state.xPhys, 0.5, mesh.passiveVoid);
    const sx = mesh.widthMm / mesh.nelx;
    const sy = mesh.heightMm / mesh.nely;
    const H = mesh.heightMm;

    const out = [
      '0', 'SECTION',
      '2', 'HEADER',
      '9', '$INSUNITS', '70', '4',
      '0', 'ENDSEC',
      '0', 'SECTION',
      '2', 'ENTITIES'
    ];

    function emitLine(layer, x1, y1, x2, y2) {
      out.push(
        '0', 'LINE',
        '8', layer,
        '10', x1.toFixed(4),
        '20', y1.toFixed(4),
        '30', '0.0000',
        '11', x2.toFixed(4),
        '21', y2.toFixed(4),
        '31', '0.0000'
      );
    }

    // Outer design envelope in CAD coordinates (+Y upward)
    emitLine('ENVELOPE', 0, 0, mesh.widthMm, 0);
    emitLine('ENVELOPE', mesh.widthMm, 0, mesh.widthMm, H);
    emitLine('ENVELOPE', mesh.widthMm, H, 0, H);
    emitLine('ENVELOPE', 0, H, 0, 0);

    // Marching-squares iso-contour entities
    for (let i = 0; i < segs.length; i++) {
      const s = segs[i];
      emitLine('CONTOUR', s[0] * sx, H - s[1] * sy, s[2] * sx, H - s[3] * sy);
    }

    out.push('0', 'ENDSEC', '0', 'EOF');
    return out.join('\n') + '\n';
  }

  /* ------------------------------------------------------------------------
     9. Hybrid Manufacturing Buy-to-Fly & Material Waste Model (Tab 3)
     ------------------------------------------------------------------------ */
  function computeHybridManufacturing(massSavedPct, billetMassKg, overhangViolations) {
    const saved = Math.max(0, Math.min(90, Number(massSavedPct) || 0));
    const billet = Math.max(0.1, Number(billetMassKg) || 1.0);
    const partMassKg = billet * (1 - saved / 100);
    const hasOverhangs = Number(overhangViolations) > 0;

    const cncInput = billet * 1.10; // solid bar stock + workholding allowance
    const castInput = partMassKg * 1.18; // near-net casting + runner/datum allowance
    const lpbfFactor = hasOverhangs ? 1.24 : 1.09; // sacrificial supports vs self-supporting
    const lpbfInput = partMassKg * lpbfFactor;

    const makeRow = (id, name, inputKg, finishStockMm, toolingNote, bestBatch) => {
      const wasteKg = Math.max(0, inputKg - partMassKg);
      return {
        id,
        name,
        partMassKg,
        inputKg,
        wasteKg,
        wastePct: (wasteKg / inputKg) * 100,
        buyToFly: inputKg / partMassKg,
        finishStockMm,
        toolingNote,
        bestBatch
      };
    };

    return {
      billetMassKg: billet,
      partMassKg,
      massSavedPct: saved,
      routes: [
        makeRow('cnc', 'CNC Hog-Out (Billet)', cncInput, 0.0, 'Fixture only · zero mold cost', '1–25 pcs'),
        makeRow('cast', 'Die-Casting + Finish CNC', castInput, 2.0, 'Hard die tooling · 0 undercuts required', '250–10,000+ pcs'),
        makeRow('lpbf', 'LPBF Additive + Finish CNC', lpbfInput, 1.5, hasOverhangs ? 'Sacrificial supports needed' : 'Self-supporting 45° DfAM build', '1–100 pcs')
      ]
    };
  }

  const api = {
    PRESETS,
    DFM_MODES,
    elementStiffnessQ4,
    buildPresetMesh,
    buildElemDofs,
    applyK,
    solveFE,
    solveFEDenseExact,
    projectDfM,
    auditDfM,
    extractIsoContours,
    createSimState,
    stepOptimizer,
    runOptimizer,
    exportContourSvg,
    exportContourDxf,
    computeHybridManufacturing
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = api;
  } else {
    globalScope.TopoModel = api;
  }
})(typeof window !== 'undefined' ? window : globalThis);
