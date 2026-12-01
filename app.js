/* ==========================================================================
   Topology Optimization & DfM Lab — Interactive UI & Canvas Renderer
   Reads all screen colours exclusively from /design/xallace-ui.css tokens.
   Canvas typography uses Iosevka Charon Mono directly. Redraws on resize
   (including the webfont-load resize event fired by /fonts/xallace-type.js).
   ========================================================================== */
(function () {
  'use strict';

  const M = window.TopoModel;
  const $ = (id) => document.getElementById(id);

  const PREF_REDUCED = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  const INITIAL_PRE_STEPS = 20;
  const MAX_AUTO_STEPS = 60;
  const MATRIX_MODES = ['unconstrained', 'dfam_overhang', 'cast_single', 'cast_split'];

  const appState = {
    view: 'optimizer',
    preset: 'cantilever',
    mode: 'unconstrained',
    volfrac: M.PRESETS.cantilever.volfrac,
    penal: M.PRESETS.cantilever.penal,
    rmin: M.PRESETS.cantilever.rmin,
    keepOuts: true,
    showEnergy: false,
    showIsoline: true,
    playing: false,
    rafId: null,
    lastStepTs: 0,
    sim: null,
    matrixKey: '',
    matrixResults: null,
    hybridBilletKg: 1.2,
    hybridSavedPct: 58,
    hybridManualSaved: false,
    tourActive: false,
    tourIndex: 0
  };

  const TOUR_STOPS = [
    {
      title: '1 · SIMP Minimum-Compliance Load Path',
      body: 'Starting from a uniform block, SIMP + Q4 FEA concentrates material into principal tension/compression truss members. Stiffness is maximized (low C / C_solid), but look at the DfM Audit: enclosed voids, mold undercuts, and >45° overhangs FAIL conventional tooling.',
      apply: () => {
        switchView('optimizer', false);
        applyConfig({ preset: 'cantilever', mode: 'unconstrained', keepOuts: true, volfrac: 0.42, penal: 3.0, rmin: 1.6 });
      }
    },
    {
      title: '2 · DfAM 45° Self-Supporting Arch',
      body: 'Enabling the bottom-up 45° overhang filter embeds additive printability directly inside the OC bisection. Every voxel rests on a ≥45° load-bearing strut from the build plate — achieving 0 overhang violations (PASS) at a modest stiffness tax.',
      apply: () => {
        switchView('optimizer', false);
        applyConfig({ preset: 'cantilever', mode: 'dfam_overhang', keepOuts: true, volfrac: 0.42, penal: 3.0, rmin: 1.6 });
      }
    },
    {
      title: '3 · Die-Cast Single-Pull (0 Undercuts, 0 Voids)',
      body: 'Single-pull casting enforces strict vertical monotonicity (+Y mold draw) with PAVA isotonic sensitivity pooling. Internal cavities and overhangs vanish completely (0 undercuts, 0 voids — PASS), trading higher bending compliance for low-cost hard-die manufacturability.',
      apply: () => {
        switchView('optimizer', false);
        applyConfig({ preset: 'cantilever', mode: 'cast_single', keepOuts: true, volfrac: 0.42, penal: 3.0, rmin: 1.6 });
      }
    },
    {
      title: '4 · Hybrid CNC Keep-Out Datum Pads',
      body: 'Preserve passive solid keep-out pads at bolt lugs and load bosses, cast or print the ρ = 0.5 near-net blank with +1.5 mm datum stock, then finish-machine Datum A and H7 bores. Compare Buy-to-Fly material waste against CNC hog-out below.',
      apply: () => {
        switchView('hybrid', false);
        drawHybrid();
      }
    }
  ];

  /* ---------- Formatting & CSS Token Helpers ---------- */
  function fmt(val, dp) {
    const d = dp === undefined ? 2 : dp;
    if (!Number.isFinite(val)) return '—';
    return val.toFixed(d).replace('-', '\u2212');
  }

  function fmtSignedPct(val, dp) {
    const d = dp === undefined ? 1 : dp;
    if (!Number.isFinite(val)) return '—';
    if (val > 0.05) return '+' + val.toFixed(d) + '%';
    if (val < -0.05) return '\u2212' + Math.abs(val).toFixed(d) + '%';
    return '0.0%';
  }

  function token(name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }

  function getPalette() {
    return {
      paper: token('--draw-paper'),
      grid: token('--draw-grid'),
      ink: token('--draw-ink'),
      soft: token('--draw-ink-soft'),
      dim: token('--draw-dim'),
      fill: token('--draw-part-fill'),
      accent: token('--accent'),
      ok: token('--st-ok'),
      fail: token('--st-fail'),
      warn: token('--st-warn'),
      info: token('--st-info'),
      panel: token('--bg-panel'),
      border: token('--border')
    };
  }

  function setupCanvas(cv) {
    const dpr = window.devicePixelRatio || 1;
    const w = cv.clientWidth;
    const h = cv.clientHeight;
    if (!w || !h) return null;
    const rw = Math.round(w * dpr);
    const rh = Math.round(h * dpr);
    if (cv.width !== rw || cv.height !== rh) {
      cv.width = rw;
      cv.height = rh;
    }
    const g = cv.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { g, w, h };
  }

  function defaultBilletMass(presetId) {
    const p = M.PRESETS[presetId] || M.PRESETS.cantilever;
    // Aluminum 6061-T6 density ~ 2.70e-6 kg / mm^3
    const volMm3 = p.widthMm * p.heightMm * p.thicknessMm;
    return Math.max(0.4, Math.round(volMm3 * 2.7e-6 * 10) / 10);
  }

  /* ---------- Simulation Lifecycle ---------- */
  function stopPlaying() {
    appState.playing = false;
    if (appState.rafId !== null) {
      cancelAnimationFrame(appState.rafId);
      appState.rafId = null;
    }
    updatePlayButton();
  }

  function startPlaying() {
    if (appState.playing) return;
    if (appState.sim && appState.sim.iter >= MAX_AUTO_STEPS) {
      rebuildSim(0);
    }
    appState.playing = true;
    appState.lastStepTs = 0;
    updatePlayButton();
    appState.rafId = requestAnimationFrame(animLoop);
  }

  function togglePlaying() {
    if (appState.playing) stopPlaying();
    else startPlaying();
  }

  function animLoop(ts) {
    if (!appState.playing) return;
    if (document.hidden) {
      stopPlaying();
      return;
    }
    const interval = PREF_REDUCED ? 160 : 55;
    if (!appState.lastStepTs || ts - appState.lastStepTs >= interval) {
      appState.lastStepTs = ts;
      M.stepOptimizer(appState.sim);
      syncReadouts();
      drawMain();
      drawChart();
      if (appState.sim.iter >= MAX_AUTO_STEPS || (appState.sim.iter >= 12 && appState.sim.maxChange < 0.008)) {
        stopPlaying();
        return;
      }
    }
    appState.rafId = requestAnimationFrame(animLoop);
  }

  function rebuildSim(preSteps) {
    stopPlaying();
    const steps = preSteps === undefined ? INITIAL_PRE_STEPS : preSteps;
    appState.sim = M.createSimState({
      preset: appState.preset,
      mode: appState.mode,
      volfrac: appState.volfrac,
      penal: appState.penal,
      rmin: appState.rmin,
      keepOuts: appState.keepOuts
    });
    for (let i = 0; i < steps; i++) {
      M.stepOptimizer(appState.sim);
    }
    if (!appState.hybridManualSaved) {
      appState.hybridSavedPct = Math.round(appState.sim.audit.massSavedPct);
      $('in-hsaved').value = String(Math.max(25, Math.min(75, appState.hybridSavedPct)));
    }
    syncInputsUI();
    syncReadouts();
    drawActiveView();
  }

  function applyConfig(patch) {
    if (patch.preset !== undefined) {
      appState.preset = patch.preset;
      const p = M.PRESETS[appState.preset];
      if (patch.volfrac === undefined) appState.volfrac = p.volfrac;
      if (patch.penal === undefined) appState.penal = p.penal;
      if (patch.rmin === undefined) appState.rmin = p.rmin;
      appState.hybridBilletKg = defaultBilletMass(appState.preset);
      appState.hybridManualSaved = false;
    }
    if (patch.mode !== undefined) appState.mode = patch.mode;
    if (patch.volfrac !== undefined) appState.volfrac = patch.volfrac;
    if (patch.penal !== undefined) appState.penal = patch.penal;
    if (patch.rmin !== undefined) appState.rmin = patch.rmin;
    if (patch.keepOuts !== undefined) appState.keepOuts = patch.keepOuts;
    rebuildSim(INITIAL_PRE_STEPS);
  }

  /* ---------- UI Synchronization ---------- */
  function updatePlayButton() {
    const btn = $('btn-play');
    if (!btn) return;
    btn.textContent = appState.playing ? '⏸ Pause' : '▶ Run';
  }

  function syncInputsUI() {
    document.querySelectorAll('#preset-grid .preset-btn').forEach((b) => {
      b.classList.toggle('active', b.dataset.preset === appState.preset);
    });
    document.querySelectorAll('#matrix-preset-grid .preset-btn').forEach((b) => {
      b.classList.toggle('active', b.dataset.mpreset === appState.preset);
    });
    document.querySelectorAll('#mode-grid .preset-btn').forEach((b) => {
      b.classList.toggle('active', b.dataset.mode === appState.mode);
    });

    const pObj = M.PRESETS[appState.preset];
    const mObj = M.DFM_MODES.find((m) => m.id === appState.mode);
    $('preset-desc').textContent = pObj ? pObj.desc : '';
    $('mode-desc').textContent = mObj ? mObj.desc : '';

    $('in-vf').value = String(appState.volfrac);
    $('in-penal').value = String(appState.penal);
    $('in-rmin').value = String(appState.rmin);
    $('o-vf').textContent = fmt(appState.volfrac, 2);
    $('o-penal').textContent = fmt(appState.penal, 1);
    $('o-rmin').textContent = fmt(appState.rmin, 1) + ' el';

    $('opt-keepouts').checked = appState.keepOuts;
    $('opt-energy').checked = appState.showEnergy;
    $('opt-isoline').checked = appState.showIsoline;

    $('in-billet').value = String(appState.hybridBilletKg);
    $('o-billet').textContent = fmt(appState.hybridBilletKg, 2) + ' kg';
    $('o-hsaved').textContent = fmt(appState.hybridSavedPct, 1) + '%';
  }

  function evaluateModeVerdict(mode, audit) {
    if (mode === 'dfam_overhang') {
      const ok = audit.overhangViolations === 0;
      return {
        cls: ok ? 'pass' : 'fail',
        word: ok ? 'PASS' : 'FAIL',
        sub: `${audit.overhangViolations} overhang >45° · ${audit.internalVoids} voids`
      };
    }
    if (mode === 'cast_single') {
      const ok = audit.singlePullUndercuts === 0 && audit.internalVoids === 0;
      return {
        cls: ok ? 'pass' : 'fail',
        word: ok ? 'PASS' : 'FAIL',
        sub: `${audit.singlePullUndercuts} undercuts · ${audit.internalVoids} internal voids`
      };
    }
    if (mode === 'cast_split') {
      const ok = audit.splitPullUndercuts === 0 && audit.internalVoids === 0;
      return {
        cls: ok ? 'pass' : 'fail',
        word: ok ? 'PASS' : 'FAIL',
        sub: `${audit.splitPullUndercuts} split undercuts · ${audit.internalVoids} voids`
      };
    }
    if (mode === 'extrude_sym') {
      return {
        cls: 'info',
        word: 'INFO · SYM',
        sub: `Y-mirror locked · ${audit.overhangViolations} overhangs · ${audit.singlePullUndercuts} undercuts`
      };
    }
    const issues = audit.overhangViolations + audit.singlePullUndercuts + audit.internalVoids;
    if (issues === 0) {
      return { cls: 'pass', word: 'PASS', sub: '0 overhangs · 0 undercuts · 0 voids' };
    }
    return {
      cls: 'warn',
      word: 'WARN · FREE',
      sub: `${audit.overhangViolations} overhangs · ${audit.singlePullUndercuts} 1P undercuts · ${audit.internalVoids} voids`
    };
  }

  function setVerdictCell(id, cls, valText, subText) {
    const el = $(id);
    if (!el) return;
    el.className = 'verdict-cell ' + cls;
    el.querySelector('.v-value').textContent = valText;
    el.querySelector('.v-sub').textContent = subText;
  }

  function syncReadouts() {
    const st = appState.sim;
    if (!st) return;
    const { mesh, audit, config } = st;
    const ratio = st.compliance / st.solidCompliance;

    setVerdictCell(
      'v-compliance',
      'info',
      fmt(ratio, 2) + '×',
      `INFO · C = ${fmt(st.compliance, 1)} (C_solid = ${fmt(st.solidCompliance, 1)}) · iter ${st.iter}`
    );

    setVerdictCell(
      'v-mass',
      'pass',
      fmt(audit.massSavedPct, 1) + '%',
      `PASS · V_f = ${fmt(st.volFrac, 3)} (target ${fmt(config.volfrac, 2)}) · M_nd ${fmt(st.grayFrac * 100, 1)}%`
    );

    const dv = evaluateModeVerdict(config.mode, audit);
    setVerdictCell('v-dfm', dv.cls, dv.word, dv.sub);

    $('chip-mesh').textContent = `${mesh.nelx} × ${mesh.nely} Q4 · ${mesh.ndof} DOF`;
    $('fig-dims').textContent = `${mesh.widthMm} × ${mesh.heightMm} × ${mesh.thicknessMm} mm`;

    const modeObj = M.DFM_MODES.find((m) => m.id === config.mode);
    $('fig-main-label').textContent =
      `FIG. 1A · ${(modeObj ? modeObj.name : config.mode).toUpperCase()} · ${appState.showEnergy ? 'STRAIN ENERGY MAP' : 'SIMP DENSITY FIELD'}`;

    $('solver-status').textContent =
      `iter ${st.iter} · max Δx ${fmt(st.maxChange, 3)} · res ${st.lastRelRes.toExponential(1)}`;

    const tagStatus = (zeroOk) => (zeroOk ? '<span class="tag-ok">PASS</span>' : '<span class="tag-fail">FAIL</span>');
    const rowHtml = [
      `<tr><th>Internal Voids (trapped)</th><td>${audit.internalVoids} · ${tagStatus(audit.internalVoids === 0)}</td></tr>`,
      `<tr><th>Single-Pull Undercuts (+Y)</th><td>${audit.singlePullUndercuts} · ${tagStatus(audit.singlePullUndercuts === 0)}</td></tr>`,
      `<tr><th>Split-Mold Undercuts</th><td>${audit.splitPullUndercuts} · ${tagStatus(audit.splitPullUndercuts === 0)}</td></tr>`,
      `<tr><th>&gt;45° AM Overhang Cells</th><td>${audit.overhangViolations} · ${tagStatus(audit.overhangViolations === 0)}</td></tr>`,
      `<tr><th>Non-Discreteness M_nd</th><td class="tag-info">${fmt(st.grayFrac * 100, 1)}% · INFO</td></tr>`,
      `<tr><th>Active Mode Constraint</th><td><span class="${dv.cls === 'pass' ? 'tag-ok' : (dv.cls === 'fail' ? 'tag-fail' : (dv.cls === 'warn' ? 'tag-warn' : 'tag-info'))}">${dv.word}</span></td></tr>`
    ];
    $('tbl-audit').innerHTML = rowHtml.join('');
  }

  /* ---------- Core Field & Engineering Symbol Canvas Renderer ---------- */
  function renderTopologyField(g, w, h, st, opts) {
    const C = getPalette();
    const { mesh } = st;
    const compact = Boolean(opts && opts.compact);
    const showEnergy = Boolean(opts && opts.showEnergy);
    const showIsoline = opts && opts.showIsoline !== undefined ? opts.showIsoline : true;

    // Paper & subtle engineering grid
    g.fillStyle = C.paper;
    g.fillRect(0, 0, w, h);
    g.strokeStyle = C.grid;
    g.lineWidth = 1;
    const gridStep = compact ? 18 : 24;
    for (let x = 0.5; x < w; x += gridStep) {
      g.beginPath(); g.moveTo(x, 0); g.lineTo(x, h); g.stroke();
    }
    for (let y = 0.5; y < h; y += gridStep) {
      g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke();
    }

    const padX = compact ? 22 : 48;
    const padTop = compact ? 24 : 36;
    const padBot = compact ? 30 : 44;
    const availW = Math.max(40, w - padX * 2);
    const availH = Math.max(40, h - padTop - padBot);
    const cell = Math.min(availW / mesh.nelx, availH / mesh.nely);
    const drawW = cell * mesh.nelx;
    const drawH = cell * mesh.nely;
    const ox = Math.floor((w - drawW) / 2);
    const oy = Math.floor(padTop + (availH - drawH) / 2);

    // Subtle envelope backdrop
    g.fillStyle = C.fill;
    g.fillRect(ox, oy, drawW, drawH);

    // Precompute max strain energy for log-normalized heatmap if enabled
    let maxLogE = 1e-12;
    if (showEnergy && st.energy) {
      for (let e = 0; e < mesh.nelem; e++) {
        if (mesh.passiveVoid[e]) continue;
        const lv = Math.log10(1 + st.energy[e] * 80);
        if (lv > maxLogE) maxLogE = lv;
      }
    }

    // Render density or strain-energy cells using ONLY frozen palette tokens + globalAlpha
    for (let ey = 0; ey < mesh.nely; ey++) {
      const py = oy + ey * cell;
      for (let ex = 0; ex < mesh.nelx; ex++) {
        const e = ey * mesh.nelx + ex;
        const px = ox + ex * cell;

        if (mesh.passiveVoid[e]) {
          g.save();
          g.fillStyle = C.paper;
          g.fillRect(px, py, cell + 0.4, cell + 0.4);
          g.strokeStyle = C.grid;
          g.lineWidth = 0.8;
          g.beginPath();
          g.moveTo(px, py + cell);
          g.lineTo(px + cell, py);
          g.stroke();
          g.restore();
          continue;
        }

        const rho = st.xPhys[e];
        if (rho < 0.04 && !showEnergy) continue;

        if (showEnergy && st.energy) {
          const norm = Math.min(1, Math.log10(1 + st.energy[e] * 80) / maxLogE);
          if (rho > 0.05) {
            g.save();
            if (norm < 0.38) {
              g.fillStyle = C.info;
              g.globalAlpha = 0.14 + 0.60 * (norm / 0.38) * rho;
            } else if (norm < 0.72) {
              g.fillStyle = C.accent;
              g.globalAlpha = 0.30 + 0.58 * ((norm - 0.38) / 0.34) * rho;
            } else {
              g.fillStyle = C.fail;
              g.globalAlpha = 0.52 + 0.45 * ((norm - 0.72) / 0.28) * rho;
            }
            g.fillRect(px, py, cell + 0.45, cell + 0.45);
            g.restore();
          }
        } else {
          g.save();
          g.fillStyle = C.ink;
          g.globalAlpha = Math.max(0, Math.min(0.92, (rho - 0.03) * 0.92));
          g.fillRect(px, py, cell + 0.45, cell + 0.45);
          g.restore();
        }
      }
    }

    // CNC Keep-Out Datum Pads hatching (green --st-ok overlay)
    if (st.config.keepOuts) {
      g.save();
      g.strokeStyle = C.ok;
      g.lineWidth = compact ? 0.9 : 1.1;
      g.globalAlpha = 0.78;
      for (let ey = 0; ey < mesh.nely; ey++) {
        for (let ex = 0; ex < mesh.nelx; ex++) {
          const e = ey * mesh.nelx + ex;
          if (!mesh.passiveSolid[e]) continue;
          const px = ox + ex * cell;
          const py = oy + ey * cell;
          g.strokeRect(px + 0.5, py + 0.5, cell - 1, cell - 1);
          g.beginPath();
          g.moveTo(px + 1, py + cell - 1);
          g.lineTo(px + cell - 1, py + 1);
          g.stroke();
        }
      }
      g.restore();
    }

    // Smooth marching-squares rho = 0.5 CAD isoline
    if (showIsoline) {
      const segs = M.extractIsoContours(mesh.nelx, mesh.nely, st.xPhys, 0.5, mesh.passiveVoid);
      g.save();
      g.strokeStyle = showEnergy ? C.ink : C.accent;
      g.lineWidth = compact ? 1.45 : 2.0;
      g.lineCap = 'round';
      g.lineJoin = 'round';
      g.beginPath();
      for (let i = 0; i < segs.length; i++) {
        const s = segs[i];
        g.moveTo(ox + s[0] * cell, oy + s[1] * cell);
        g.lineTo(ox + s[2] * cell, oy + s[3] * cell);
      }
      g.stroke();
      g.restore();
    }

    // Design envelope dashed border
    g.save();
    g.strokeStyle = C.dim;
    g.lineWidth = 1;
    g.setLineDash([7, 4]);
    g.strokeRect(ox, oy, drawW, drawH);
    g.restore();

    // Manufacturing constraint axis / build plate / mold pull cue
    drawManufacturingCue(g, ox, oy, drawW, drawH, cell, st, C, compact);

    // Mechanical supports & load arrows
    drawBoundaryConditions(g, ox, oy, cell, mesh, C, compact);

    // Dimensions & corner badge
    if (!compact) {
      drawDimensions(g, ox, oy, drawW, drawH, mesh, C);
    } else if (opts && opts.badgeText) {
      g.save();
      g.font = '600 10.5px "Iosevka Charon Mono", ui-monospace, monospace';
      const tw = g.measureText(opts.badgeText).width;
      const bx = w - tw - 16;
      const by = 8;
      g.fillStyle = C.paper;
      g.globalAlpha = 0.90;
      g.fillRect(bx - 5, by - 2, tw + 10, 17);
      g.globalAlpha = 1;
      g.fillStyle = C.accent;
      g.textAlign = 'left';
      g.textBaseline = 'top';
      g.fillText(opts.badgeText, bx, by);
      g.restore();
    }
  }

  function drawManufacturingCue(g, ox, oy, drawW, drawH, cell, st, C, compact) {
    const mode = st.config.mode;
    g.save();
    g.font = (compact ? '500 9.5px' : '600 10.5px') + ' "Iosevka Charon Mono", ui-monospace, monospace';

    if (mode === 'dfam_overhang') {
      // Build plate line along bottom
      const by = oy + drawH + 3;
      g.strokeStyle = C.ok;
      g.lineWidth = 2.2;
      g.beginPath();
      g.moveTo(ox - 6, by);
      g.lineTo(ox + drawW + 6, by);
      g.stroke();
      const label = compact ? 'BUILD PLATE ↑ 45°' : 'BUILD PLATE · ↑ +Z 45° SELF-SUPPORT';
      g.fillStyle = C.ok;
      g.textAlign = 'center';
      g.textBaseline = 'top';
      g.fillText(label, ox + drawW / 2, by + 4);
    } else if (mode === 'cast_single') {
      const by = oy + drawH + 3;
      g.strokeStyle = C.info;
      g.lineWidth = 2.0;
      g.beginPath();
      g.moveTo(ox - 4, by);
      g.lineTo(ox + drawW + 4, by);
      g.stroke();
      const label = compact ? '↑ SINGLE-PULL (+Y)' : 'MOLD FLOOR · ↑ OPEN-TOP SINGLE-PULL (+Y)';
      g.fillStyle = C.info;
      g.textAlign = 'center';
      g.textBaseline = 'top';
      g.fillText(label, ox + drawW / 2, by + 4);
    } else if (mode === 'cast_split') {
      const midY = oy + (Math.floor(st.mesh.nely / 2) + 0.5) * cell;
      g.strokeStyle = C.info;
      g.lineWidth = 1.2;
      g.setLineDash([8, 4]);
      g.beginPath();
      g.moveTo(ox - 10, midY);
      g.lineTo(ox + drawW + 10, midY);
      g.stroke();
      g.setLineDash([]);
      const label = compact ? 'PARTING LINE ↑↓' : 'SPLIT-MOLD PARTING LINE (↑ COPE / ↓ DRAG)';
      const tw = g.measureText(label).width;
      const lx = ox + drawW / 2;
      const ly = oy + drawH + 6;
      g.fillStyle = C.paper;
      g.fillRect(lx - tw / 2 - 4, ly - 1, tw + 8, 13);
      g.fillStyle = C.info;
      g.textAlign = 'center';
      g.textBaseline = 'top';
      g.fillText(label, lx, ly);
    } else if (mode === 'extrude_sym') {
      const midY = oy + (st.mesh.nely / 2) * cell;
      g.strokeStyle = C.dim;
      g.lineWidth = 1.1;
      g.setLineDash([12, 3, 2, 3]);
      g.beginPath();
      g.moveTo(ox - 8, midY);
      g.lineTo(ox + drawW + 8, midY);
      g.stroke();
      g.setLineDash([]);
    }
    g.restore();
  }

  function drawBoundaryConditions(g, ox, oy, cell, mesh, C, compact) {
    g.save();
    g.strokeStyle = C.soft;
    g.fillStyle = C.soft;
    g.lineWidth = compact ? 1.3 : 1.7;

    for (let i = 0; i < mesh.supports.length; i++) {
      const s = mesh.supports[i];
      if (s.type === 'fixed-wall') {
        const x = ox + s.x0 * cell;
        const y0 = oy + s.y0 * cell;
        const y1 = oy + s.y1 * cell;
        g.beginPath();
        g.moveTo(x - 1, y0);
        g.lineTo(x - 1, y1);
        g.stroke();
        const step = compact ? 8 : 10;
        for (let y = y0 + 2; y <= y1; y += step) {
          g.beginPath();
          g.moveTo(x - 1, y);
          g.lineTo(x - (compact ? 7 : 9), y + 6);
          g.stroke();
        }
      } else if (s.type === 'fixed-top') {
        const y = oy + s.y0 * cell;
        const x0 = ox + s.x0 * cell;
        const x1 = ox + s.x1 * cell;
        g.beginPath();
        g.moveTo(x0, y - 1);
        g.lineTo(x1, y - 1);
        g.stroke();
        const step = compact ? 8 : 10;
        for (let x = x0 + 3; x <= x1; x += step) {
          g.beginPath();
          g.moveTo(x, y - 1);
          g.lineTo(x - 6, y - (compact ? 7 : 9));
          g.stroke();
        }
      } else if (s.type === 'sym-x') {
        const x = ox + s.x0 * cell;
        const y0 = oy + s.y0 * cell;
        const y1 = oy + s.y1 * cell;
        g.save();
        g.setLineDash([6, 3, 2, 3]);
        g.strokeStyle = C.info;
        g.beginPath();
        g.moveTo(x - 2, y0 - 6);
        g.lineTo(x - 2, y1 + 6);
        g.stroke();
        g.restore();
        const r = compact ? 2.5 : 3.2;
        const cnt = 4;
        for (let k = 0; k < cnt; k++) {
          const cy = y0 + ((k + 0.5) / cnt) * (y1 - y0);
          g.beginPath();
          g.arc(x - r - 3, cy, r, 0, Math.PI * 2);
          g.stroke();
        }
      } else if (s.type === 'pin' || s.type === 'roller-y') {
        const x = ox + s.x * cell;
        const y = oy + s.y * cell;
        const sz = compact ? 6 : 8;
        g.beginPath();
        g.moveTo(x, y);
        g.lineTo(x - sz, y + sz * 1.15);
        g.lineTo(x + sz, y + sz * 1.15);
        g.closePath();
        g.stroke();
        if (s.type === 'roller-y') {
          g.beginPath();
          g.arc(x - sz * 0.45, y + sz * 1.45, 2.2, 0, Math.PI * 2);
          g.arc(x + sz * 0.45, y + sz * 1.45, 2.2, 0, Math.PI * 2);
          g.stroke();
        }
      }
    }

    // External load arrow(s) in --st-fail
    for (let i = 0; i < mesh.loads.length; i++) {
      const ld = mesh.loads[i];
      const lx = ox + ld.x * cell;
      const ly = oy + ld.y * cell;
      const len = compact ? 18 : 26;
      const tailY = ly - len;

      g.strokeStyle = C.fail;
      g.fillStyle = C.fail;
      g.lineWidth = compact ? 1.8 : 2.4;
      g.beginPath();
      g.moveTo(lx, tailY);
      g.lineTo(lx, ly - 2);
      g.stroke();

      // Arrowhead pointing down onto load node
      g.beginPath();
      g.moveTo(lx, ly);
      g.lineTo(lx - (compact ? 4 : 5.5), ly - (compact ? 7 : 9));
      g.lineTo(lx + (compact ? 4 : 5.5), ly - (compact ? 7 : 9));
      g.closePath();
      g.fill();

      if (!compact) {
        g.font = '600 11px "Iosevka Charon Mono", ui-monospace, monospace';
        const txt = 'F_y';
        const tw = g.measureText(txt).width;
        const tx = Math.min(ox + mesh.nelx * cell + 8, lx + 8);
        const ty = tailY + 4;
        g.fillStyle = C.paper;
        g.fillRect(tx - 3, ty - 7, tw + 6, 14);
        g.fillStyle = C.fail;
        g.textAlign = 'left';
        g.textBaseline = 'middle';
        g.fillText(txt, tx, ty);
      }
    }
    g.restore();
  }

  function drawDimensions(g, ox, oy, drawW, drawH, mesh, C) {
    g.save();
    g.font = '500 10.5px "Iosevka Charon Mono", ui-monospace, monospace';
    g.fillStyle = C.dim;
    g.strokeStyle = C.dim;
    g.lineWidth = 0.9;

    // Top width dimension
    const ty = oy - 14;
    g.beginPath();
    g.moveTo(ox, ty);
    g.lineTo(ox + drawW, ty);
    g.moveTo(ox, ty - 4);
    g.lineTo(ox, ty + 4);
    g.moveTo(ox + drawW, ty - 4);
    g.lineTo(ox + drawW, ty + 4);
    g.stroke();

    const wLbl = `${mesh.widthMm} mm`;
    const wTw = g.measureText(wLbl).width;
    g.fillStyle = C.paper;
    g.fillRect(ox + drawW / 2 - wTw / 2 - 5, ty - 7, wTw + 10, 14);
    g.fillStyle = C.soft;
    g.textAlign = 'center';
    g.textBaseline = 'middle';
    g.fillText(wLbl, ox + drawW / 2, ty);

    // Right height label
    const rx = ox + drawW + 18;
    const hLbl = `${mesh.heightMm}`;
    g.fillStyle = C.dim;
    g.textAlign = 'left';
    g.fillText(hLbl + ' mm', rx, oy + drawH / 2);

    // Legend top-left corner inside canvas
    if (mesh.passiveVoid && mesh.presetId === 'lbracket') {
      g.fillStyle = C.dim;
      g.textAlign = 'center';
      const cutCx = ox + drawW * 0.72;
      const cutCy = oy + drawH * 0.28;
      g.fillText('PASSIVE VOID', cutCx, cutCy);
    }
    g.restore();
  }

  /* ---------- FIG. 1A & 1B Rendering ---------- */
  function drawMain() {
    const cv = $('cv-main');
    if (!cv || !cv.offsetParent || !appState.sim) return;
    const ctx = setupCanvas(cv);
    if (!ctx) return;
    renderTopologyField(ctx.g, ctx.w, ctx.h, appState.sim, {
      compact: false,
      showEnergy: appState.showEnergy,
      showIsoline: appState.showIsoline
    });
  }

  function drawChart() {
    const cv = $('cv-chart');
    if (!cv || !cv.offsetParent || !appState.sim) return;
    const ctx = setupCanvas(cv);
    if (!ctx) return;
    const { g, w, h } = ctx;
    const C = getPalette();
    const hist = appState.sim.history;

    g.fillStyle = C.paper;
    g.fillRect(0, 0, w, h);

    const padL = 48;
    const padR = 46;
    const padT = 18;
    const padB = 26;
    const pw = Math.max(40, w - padL - padR);
    const ph = Math.max(30, h - padT - padB);

    // Horizontal gridlines
    g.strokeStyle = C.grid;
    g.lineWidth = 1;
    for (let k = 0; k <= 4; k++) {
      const y = padT + (k / 4) * ph;
      g.beginPath(); g.moveTo(padL, y); g.lineTo(padL + pw, y); g.stroke();
    }

    // Axes
    g.strokeStyle = C.dim;
    g.lineWidth = 1;
    g.beginPath();
    g.moveTo(padL, padT);
    g.lineTo(padL, padT + ph);
    g.lineTo(padL + pw, padT + ph);
    g.lineTo(padL + pw, padT);
    g.stroke();

    let maxRatio = 2.0;
    let minRatio = 1.0;
    for (let i = 0; i < hist.length; i++) {
      if (hist[i].ratio > maxRatio) maxRatio = hist[i].ratio;
      if (hist[i].ratio < minRatio) minRatio = hist[i].ratio;
    }
    const yMin = Math.max(0.5, Math.floor(minRatio * 0.9 * 2) / 2);
    const yMax = Math.max(yMin + 1.0, Math.ceil(maxRatio * 1.08));
    const maxIter = Math.max(10, hist[hist.length - 1].iter);

    const X = (it) => padL + (it / maxIter) * pw;
    const YC = (r) => padT + ph - ((r - yMin) / (yMax - yMin)) * ph;
    const YG = (gf) => padT + ph - gf * ph;

    // Area under compliance curve
    if (hist.length >= 2) {
      g.save();
      g.beginPath();
      g.moveTo(X(hist[0].iter), padT + ph);
      for (let i = 0; i < hist.length; i++) g.lineTo(X(hist[i].iter), YC(hist[i].ratio));
      g.lineTo(X(hist[hist.length - 1].iter), padT + ph);
      g.closePath();
      g.fillStyle = C.accent;
      g.globalAlpha = 0.12;
      g.fill();
      g.restore();

      // Compliance ratio line (--accent)
      g.strokeStyle = C.accent;
      g.lineWidth = 2.0;
      g.beginPath();
      for (let i = 0; i < hist.length; i++) {
        const x = X(hist[i].iter);
        const y = YC(hist[i].ratio);
        if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
      }
      g.stroke();

      // Gray index M_nd line (--st-info dashed)
      g.save();
      g.strokeStyle = C.info;
      g.lineWidth = 1.5;
      g.setLineDash([5, 4]);
      g.beginPath();
      for (let i = 0; i < hist.length; i++) {
        const x = X(hist[i].iter);
        const y = YG(hist[i].grayFrac);
        if (i === 0) g.moveTo(x, y); else g.lineTo(x, y);
      }
      g.stroke();
      g.restore();
    }

    // Current endpoint dots
    const last = hist[hist.length - 1];
    g.fillStyle = C.accent;
    g.beginPath(); g.arc(X(last.iter), YC(last.ratio), 3.4, 0, Math.PI * 2); g.fill();
    g.fillStyle = C.info;
    g.beginPath(); g.arc(X(last.iter), YG(last.grayFrac), 3.0, 0, Math.PI * 2); g.fill();

    // Axis labels
    g.font = '500 10px "Iosevka Charon Mono", ui-monospace, monospace';
    g.fillStyle = C.accent;
    g.textAlign = 'right';
    g.textBaseline = 'middle';
    g.fillText(fmt(yMax, 1) + '×', padL - 6, padT + 4);
    g.fillText(fmt(yMin, 1) + '×', padL - 6, padT + ph - 2);

    g.fillStyle = C.info;
    g.textAlign = 'left';
    g.fillText('100%', padL + pw + 6, padT + 4);
    g.fillText('0%', padL + pw + 6, padT + ph - 2);

    g.fillStyle = C.dim;
    g.textAlign = 'center';
    g.textBaseline = 'top';
    g.fillText('iter 0', padL, padT + ph + 7);
    g.fillText(`iter ${last.iter}`, padL + pw, padT + ph + 7);
    g.fillStyle = C.soft;
    g.fillText(`C/C_solid = ${fmt(last.ratio, 2)}×   ·   M_nd = ${fmt(last.grayFrac * 100, 1)}%`, padL + pw / 2, padT + ph + 7);
  }

  /* ---------- Tab 2: DfM 4-Way Matrix ---------- */
  function currentMatrixKey() {
    return [
      appState.preset,
      appState.volfrac.toFixed(2),
      appState.penal.toFixed(1),
      appState.rmin.toFixed(1),
      appState.keepOuts ? '1' : '0'
    ].join('|');
  }

  function ensureMatrixComputed(force) {
    const key = currentMatrixKey();
    if (!force && appState.matrixResults && appState.matrixKey === key) return;
    const results = {};
    for (let i = 0; i < MATRIX_MODES.length; i++) {
      const m = MATRIX_MODES[i];
      results[m] = M.runOptimizer({
        preset: appState.preset,
        mode: m,
        volfrac: appState.volfrac,
        penal: appState.penal,
        rmin: appState.rmin,
        keepOuts: appState.keepOuts
      }, 22);
    }
    appState.matrixResults = results;
    appState.matrixKey = key;
  }

  function drawMatrix() {
    const view = $('view-matrix');
    if (!view || !view.classList.contains('active')) return;
    ensureMatrixComputed(false);
    const res = appState.matrixResults;
    const baseC = res.unconstrained.compliance;
    const pObj = M.PRESETS[appState.preset];

    $('matrix-summary').textContent =
      `Preset: ${pObj.name} (${pObj.nelx}×${pObj.nely}) · V_f = ${fmt(appState.volfrac, 2)} · p = ${fmt(appState.penal, 1)} · r_min = ${fmt(appState.rmin, 1)} · 22 OC iterations each.`;

    const rows = [];
    rows.push(
      '<thead><tr>' +
      '<th>DfM Mode</th><th>C / C_solid</th><th>Stiffness Tax (ΔC)</th><th>Gray M_nd</th>' +
      '<th>Voids</th><th>1-Pull</th><th>2-Piece</th><th>&gt;45° OH</th><th>Audit</th>' +
      '</tr></thead><tbody>'
    );

    for (let i = 0; i < MATRIX_MODES.length; i++) {
      const m = MATRIX_MODES[i];
      const st = res[m];
      const a = st.audit;
      const ratio = st.compliance / st.solidCompliance;
      const taxPct = ((st.compliance - baseC) / baseC) * 100;
      const modeObj = M.DFM_MODES.find((x) => x.id === m);
      const dv = evaluateModeVerdict(m, a);

      const chipEl = $('mchip-' + m);
      if (chipEl) {
        chipEl.className = 'chip ' + (dv.cls === 'pass' ? 'ok' : dv.cls);
        chipEl.textContent = m === 'unconstrained' ? 'BASELINE' : dv.word;
      }

      const cv = $('cv-m-' + m);
      if (cv && cv.offsetParent) {
        const ctx = setupCanvas(cv);
        if (ctx) {
          const badge = m === 'unconstrained'
            ? `C/C_s ${fmt(ratio, 2)}×`
            : `C/C_s ${fmt(ratio, 2)}× (${fmtSignedPct(taxPct, 0)})`;
          renderTopologyField(ctx.g, ctx.w, ctx.h, st, {
            compact: true,
            showEnergy: false,
            showIsoline: true,
            badgeText: badge
          });
        }
      }

      const taxStr = m === 'unconstrained' ? '0.0% (ref)' : fmtSignedPct(taxPct, 1);
      const tagCls = dv.cls === 'pass' ? 'tag-ok' : (dv.cls === 'fail' ? 'tag-fail' : (dv.cls === 'warn' ? 'tag-warn' : 'tag-info'));
      rows.push(
        `<tr>` +
        `<th>${modeObj ? modeObj.name : m}</th>` +
        `<td>${fmt(ratio, 2)}×</td>` +
        `<td class="${m === 'unconstrained' ? 'tag-info' : (taxPct > 120 ? 'tag-warn' : '')}">${taxStr}</td>` +
        `<td>${fmt(st.grayFrac * 100, 1)}%</td>` +
        `<td class="${a.internalVoids === 0 ? 'tag-ok' : 'tag-fail'}">${a.internalVoids}</td>` +
        `<td class="${a.singlePullUndercuts === 0 ? 'tag-ok' : 'tag-fail'}">${a.singlePullUndercuts}</td>` +
        `<td class="${a.splitPullUndercuts === 0 ? 'tag-ok' : 'tag-fail'}">${a.splitPullUndercuts}</td>` +
        `<td class="${a.overhangViolations === 0 ? 'tag-ok' : 'tag-fail'}">${a.overhangViolations}</td>` +
        `<td class="${tagCls}">${dv.word}</td>` +
        `</tr>`
      );
    }
    rows.push('</tbody>');
    $('tbl-matrix').innerHTML = rows.join('');
  }

  /* ---------- Tab 3: CNC Hybrid Workflow ---------- */
  function drawHybrid() {
    const view = $('view-hybrid');
    if (!view || !view.classList.contains('active') || !appState.sim) return;

    // 1. Update economics table and buy-to-fly bars
    const econ = M.computeHybridManufacturing(
      appState.hybridSavedPct,
      appState.hybridBilletKg,
      appState.sim.audit.overhangViolations
    );
    $('o-billet').textContent = fmt(appState.hybridBilletKg, 2) + ' kg';
    $('o-hsaved').textContent = fmt(appState.hybridSavedPct, 1) + '%';

    const tblRows = [
      '<thead><tr><th>Manufacturing Route</th><th>Input (kg)</th><th>Part (kg)</th><th>Waste</th><th>Buy-to-Fly</th><th>Finish Stock</th></tr></thead><tbody>'
    ];
    for (let i = 0; i < econ.routes.length; i++) {
      const r = econ.routes[i];
      const btfCls = r.buyToFly > 1.8 ? 'tag-fail' : (r.buyToFly > 1.2 ? 'tag-warn' : 'tag-ok');
      tblRows.push(
        `<tr>` +
        `<th>${r.name}</th>` +
        `<td>${fmt(r.inputKg, 2)}</td>` +
        `<td>${fmt(r.partMassKg, 2)}</td>` +
        `<td>${fmt(r.wasteKg, 2)} kg (${fmt(r.wastePct, 0)}%)</td>` +
        `<td class="${btfCls}">${fmt(r.buyToFly, 2)} : 1</td>` +
        `<td>${r.finishStockMm > 0 ? '+' + fmt(r.finishStockMm, 1) + ' mm' : 'Full billet'}</td>` +
        `</tr>`
      );
    }
    tblRows.push('</tbody>');
    $('tbl-hybrid').innerHTML = tblRows.join('');

    const maxInput = Math.max(...econ.routes.map((r) => r.inputKg), 0.1);
    $('btf-bars').innerHTML = econ.routes.map((r) => {
      const partPct = (r.partMassKg / maxInput) * 100;
      const wastePct = (r.wasteKg / maxInput) * 100;
      return (
        `<div class="btf-row">` +
        `<div class="btf-head"><span>${r.name} · ${r.bestBatch}</span><strong>BTF ${fmt(r.buyToFly, 2)}:1 · ${r.toolingNote}</strong></div>` +
        `<div class="btf-track">` +
        `<div class="btf-part" style="width:${partPct.toFixed(1)}%"></div>` +
        `<div class="btf-waste${r.buyToFly > 1.8 ? ' high' : ''}" style="width:${wastePct.toFixed(1)}%"></div>` +
        `</div></div>`
      );
    }).join('');

    const ohCount = appState.sim.audit.overhangViolations;
    const castCount = appState.sim.audit.singlePullUndercuts + appState.sim.audit.internalVoids;
    $('hybrid-callouts').innerHTML = [
      `<div class="issue-item ${ohCount === 0 ? 'ok' : 'warn'}"><strong>${ohCount === 0 ? 'PASS' : 'WARN'} · LPBF Hybrid:</strong> ${ohCount === 0 ? 'Zero >45° overhangs minimize powder/support loss (BTF ' + fmt(econ.routes[2].buyToFly, 2) + ':1).' : ohCount + ' overhang cells require sacrificial supports (+15% powder/removal stock).'}</div>`,
      `<div class="issue-item ${castCount === 0 ? 'ok' : 'note'}"><strong>${castCount === 0 ? 'PASS' : 'INFO'} · Die-Cast Hybrid:</strong> ${castCount === 0 ? 'Zero single-pull undercuts and 0 internal voids — ready for 2-plate die + 2.0 mm datum CNC skim.' : 'Current mode has ' + castCount + ' casting undercut/void cells; switch to Single-Pull or Split-Mold Cast for hard tooling.'}</div>`
    ].join('');

    // 2. Render 3-stage pipeline canvas
    const cv = $('cv-hybrid');
    if (!cv || !cv.offsetParent) return;
    const ctx = setupCanvas(cv);
    if (!ctx) return;
    const { g, w, h } = ctx;
    const C = getPalette();
    const st = appState.sim;
    const { mesh } = st;

    g.fillStyle = C.paper;
    g.fillRect(0, 0, w, h);
    g.strokeStyle = C.grid;
    g.lineWidth = 1;
    for (let x = 0.5; x < w; x += 22) { g.beginPath(); g.moveTo(x, 0); g.lineTo(x, h); g.stroke(); }
    for (let y = 0.5; y < h; y += 22) { g.beginPath(); g.moveTo(0, y); g.lineTo(w, y); g.stroke(); }

    const stages = [
      { id: 1, title: 'STAGE 1 · ENVELOPE & KEEP-OUTS', sub: 'Raw billet + Datum A & load pads' },
      { id: 2, title: 'STAGE 2 · NEAR-NET SIMP (ρ = 0.5)', sub: 'Cast / LPBF blank +1.5 mm stock' },
      { id: 3, title: 'STAGE 3 · FINISH CNC DATUMS', sub: 'Skimmed Datum A & H7 bores' }
    ];
    const gap = w < 620 ? 10 : 20;
    const padX = w < 620 ? 10 : 18;
    const boxW = (w - padX * 2 - gap * 2) / 3;
    const boxY = 34;
    const boxH = h - 62;
    const segs = M.extractIsoContours(mesh.nelx, mesh.nely, st.xPhys, 0.5, mesh.passiveVoid);

    for (let si = 0; si < 3; si++) {
      const bx = padX + si * (boxW + gap);

      // Stage frame
      g.strokeStyle = C.border;
      g.lineWidth = 1;
      g.strokeRect(bx, boxY, boxW, boxH);

      // Stage title header
      g.font = '600 10px "Iosevka Charon Mono", ui-monospace, monospace';
      g.fillStyle = si === 2 ? C.ok : (si === 1 ? C.accent : C.soft);
      g.textAlign = 'left';
      g.textBaseline = 'bottom';
      const shortTitle = w < 720 ? `STAGE ${si + 1}` : stages[si].title;
      g.fillText(shortTitle, bx + 2, boxY - 8);

      // Subtitle below frame
      g.fillStyle = C.dim;
      g.textBaseline = 'top';
      const shortSub = w < 720 ? (si === 0 ? 'Billet & Keep-Outs' : (si === 1 ? 'Near-Net Blank' : 'Datum A + H7')) : stages[si].sub;
      g.fillText(shortSub, bx + 2, boxY + boxH + 7);

      // Connector arrow between stages
      if (si < 2) {
        const ax0 = bx + boxW + 3;
        const ax1 = bx + boxW + gap - 3;
        const ay = boxY + boxH / 2;
        g.strokeStyle = C.accent;
        g.fillStyle = C.accent;
        g.lineWidth = 1.6;
        g.beginPath(); g.moveTo(ax0, ay); g.lineTo(ax1, ay); g.stroke();
        g.beginPath(); g.moveTo(ax1, ay); g.lineTo(ax1 - 5, ay - 3.5); g.lineTo(ax1 - 5, ay + 3.5); g.closePath(); g.fill();
      }

      // Compute inner mesh placement
      const innerPad = 14;
      const cell = Math.min((boxW - innerPad * 2) / mesh.nelx, (boxH - innerPad * 2) / mesh.nely);
      const dw = cell * mesh.nelx;
      const dh = cell * mesh.nely;
      const ox = bx + (boxW - dw) / 2;
      const oy = boxY + (boxH - dh) / 2;

      if (si === 0) {
        // Stage 1: full raw design envelope + keep-out pads highlighted
        g.fillStyle = C.fill;
        g.fillRect(ox, oy, dw, dh);
        g.strokeStyle = C.soft;
        g.lineWidth = 1.3;
        g.setLineDash([6, 3]);
        g.strokeRect(ox, oy, dw, dh);
        g.setLineDash([]);
        for (let ey = 0; ey < mesh.nely; ey++) {
          for (let ex = 0; ex < mesh.nelx; ex++) {
            const e = ey * mesh.nelx + ex;
            if (mesh.passiveVoid[e]) {
              g.fillStyle = C.paper;
              g.fillRect(ox + ex * cell, oy + ey * cell, cell + 0.4, cell + 0.4);
            } else if (mesh.passiveSolid[e]) {
              g.save();
              g.fillStyle = C.ok;
              g.globalAlpha = 0.45;
              g.fillRect(ox + ex * cell, oy + ey * cell, cell + 0.3, cell + 0.3);
              g.restore();
            }
          }
        }
        g.fillStyle = C.ok;
        g.font = '600 9.5px "Iosevka Charon Mono", ui-monospace, monospace';
        g.textAlign = 'center';
        g.textBaseline = 'middle';
        g.fillText('KEEP-OUT PADS', ox + dw / 2, oy + dh - 10);
      } else if (si === 1) {
        // Stage 2: near-net SIMP blank + +1.5 mm oversized stock halo
        for (let ey = 0; ey < mesh.nely; ey++) {
          for (let ex = 0; ex < mesh.nelx; ex++) {
            const e = ey * mesh.nelx + ex;
            if (mesh.passiveVoid[e] || st.xPhys[e] < 0.5) continue;
            g.save();
            g.fillStyle = C.accent;
            g.globalAlpha = 0.25;
            g.fillRect(ox + ex * cell, oy + ey * cell, cell + 0.4, cell + 0.4);
            g.restore();
          }
        }
        // Oversized finish stock halo around keep-out pads
        g.save();
        g.strokeStyle = C.warn;
        g.lineWidth = 1.6;
        g.setLineDash([3, 2]);
        for (let ey = 0; ey < mesh.nely; ey++) {
          for (let ex = 0; ex < mesh.nelx; ex++) {
            if (!mesh.passiveSolid[ey * mesh.nelx + ex]) continue;
            g.strokeRect(ox + ex * cell - 2, oy + ey * cell - 2, cell + 4, cell + 4);
          }
        }
        g.restore();
        // Contour outline
        g.strokeStyle = C.accent;
        g.lineWidth = 1.8;
        g.beginPath();
        for (let i = 0; i < segs.length; i++) {
          const s = segs[i];
          g.moveTo(ox + s[0] * cell, oy + s[1] * cell);
          g.lineTo(ox + s[2] * cell, oy + s[3] * cell);
        }
        g.stroke();
      } else {
        // Stage 3: finish CNC machined part + Datum A plane + H7 bores
        for (let ey = 0; ey < mesh.nely; ey++) {
          for (let ex = 0; ex < mesh.nelx; ex++) {
            const e = ey * mesh.nelx + ex;
            if (mesh.passiveVoid[e] || st.xPhys[e] < 0.5) continue;
            g.save();
            g.fillStyle = C.ink;
            g.globalAlpha = 0.45;
            g.fillRect(ox + ex * cell, oy + ey * cell, cell + 0.4, cell + 0.4);
            g.restore();
          }
        }
        g.strokeStyle = C.ink;
        g.lineWidth = 1.8;
        g.beginPath();
        for (let i = 0; i < segs.length; i++) {
          const s = segs[i];
          g.moveTo(ox + s[0] * cell, oy + s[1] * cell);
          g.lineTo(ox + s[2] * cell, oy + s[3] * cell);
        }
        g.stroke();

        // Highlight Datum A machined face (left edge or top clamp)
        g.strokeStyle = C.ok;
        g.lineWidth = 2.8;
        g.beginPath();
        if (mesh.presetId === 'lbracket') {
          g.moveTo(ox, oy); g.lineTo(ox + 11 * cell, oy);
        } else {
          g.moveTo(ox, oy); g.lineTo(ox, oy + dh);
        }
        g.stroke();

        // Precision H7 bore symbols on key datum lugs
        const borePts = mesh.presetId === 'cantilever'
          ? [[1, 3], [1, mesh.nely - 3], [mesh.nelx - 1, Math.floor(mesh.nely / 2)]]
          : (mesh.presetId === 'lbracket'
            ? [[2, 1], [8, 1], [mesh.nelx - 1, 17]]
            : [[1, 1], [mesh.nelx - 1, mesh.nely - 1]]);

        for (let b = 0; b < borePts.length; b++) {
          const cx = ox + borePts[b][0] * cell;
          const cy = oy + borePts[b][1] * cell;
          const br = Math.max(3, cell * 0.72);
          g.fillStyle = C.paper;
          g.beginPath(); g.arc(cx, cy, br, 0, Math.PI * 2); g.fill();
          g.strokeStyle = C.ok;
          g.lineWidth = 1.5;
          g.beginPath(); g.arc(cx, cy, br, 0, Math.PI * 2); g.stroke();
          g.beginPath();
          g.moveTo(cx - br - 3, cy); g.lineTo(cx + br + 3, cy);
          g.moveTo(cx, cy - br - 3); g.lineTo(cx, cy + br + 3);
          g.stroke();
        }

        // Datum A triangle & callout
        g.font = '600 9.5px "Iosevka Charon Mono", ui-monospace, monospace';
        g.fillStyle = C.ok;
        g.textAlign = 'left';
        g.textBaseline = 'top';
        g.fillText('DATUM A · ⏥ 0.02 · H7', ox + 4, oy + dh + 2);
      }
    }
  }

  function drawActiveView() {
    if (appState.view === 'optimizer') {
      drawMain();
      drawChart();
    } else if (appState.view === 'matrix') {
      drawMatrix();
    } else if (appState.view === 'hybrid') {
      drawHybrid();
    }
  }

  /* ---------- Views & Guided Tour ---------- */
  function switchView(viewName, stopTour) {
    if (stopTour) closeTour();
    appState.view = viewName;
    if (viewName !== 'optimizer') stopPlaying();
    document.querySelectorAll('.tab-btn').forEach((b) => {
      const on = b.dataset.view === viewName;
      b.classList.toggle('active', on);
      b.setAttribute('aria-selected', on ? 'true' : 'false');
    });
    document.querySelectorAll('.view').forEach((v) => {
      v.classList.toggle('active', v.id === 'view-' + viewName);
    });
    drawActiveView();
  }

  function renderTourStop() {
    const stop = TOUR_STOPS[appState.tourIndex];
    $('tour-step-chip').textContent = `STEP ${appState.tourIndex + 1} / ${TOUR_STOPS.length}`;
    $('tour-title').textContent = stop.title;
    $('tour-body').textContent = stop.body;
    $('tour-prev').disabled = appState.tourIndex === 0;
    $('tour-next').textContent = appState.tourIndex === TOUR_STOPS.length - 1 ? 'Finish ✓' : 'Next →';
    stop.apply();
  }

  function openTour() {
    appState.tourActive = true;
    appState.tourIndex = 0;
    $('tour-banner').classList.remove('hidden');
    renderTourStop();
  }

  function closeTour() {
    appState.tourActive = false;
    $('tour-banner').classList.add('hidden');
  }

  /* ---------- File Downloads (SVG & DXF) ---------- */
  function triggerDownload(filename, content, mime) {
    const blob = new Blob([content], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  /* ---------- Event Wiring ---------- */
  document.querySelectorAll('.tab-btn').forEach((btn) => {
    btn.addEventListener('click', () => switchView(btn.dataset.view, false));
  });

  document.querySelectorAll('#preset-grid .preset-btn').forEach((btn) => {
    btn.addEventListener('click', () => applyConfig({ preset: btn.dataset.preset }));
  });

  document.querySelectorAll('#matrix-preset-grid .preset-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      applyConfig({ preset: btn.dataset.mpreset });
      drawMatrix();
    });
  });

  document.querySelectorAll('#mode-grid .preset-btn').forEach((btn) => {
    btn.addEventListener('click', () => applyConfig({ mode: btn.dataset.mode }));
  });

  $('btn-play').addEventListener('click', togglePlaying);
  $('btn-step').addEventListener('click', () => {
    stopPlaying();
    M.stepOptimizer(appState.sim);
    syncReadouts();
    drawMain();
    drawChart();
  });
  $('btn-run25').addEventListener('click', () => {
    stopPlaying();
    for (let i = 0; i < 25; i++) M.stepOptimizer(appState.sim);
    syncReadouts();
    drawMain();
    drawChart();
  });
  $('btn-reset').addEventListener('click', () => rebuildSim(0));

  $('in-vf').addEventListener('input', (e) => {
    appState.volfrac = Number(e.target.value);
    $('o-vf').textContent = fmt(appState.volfrac, 2);
  });
  $('in-vf').addEventListener('change', () => rebuildSim(INITIAL_PRE_STEPS));

  $('in-penal').addEventListener('input', (e) => {
    appState.penal = Number(e.target.value);
    $('o-penal').textContent = fmt(appState.penal, 1);
  });
  $('in-penal').addEventListener('change', () => rebuildSim(INITIAL_PRE_STEPS));

  $('in-rmin').addEventListener('input', (e) => {
    appState.rmin = Number(e.target.value);
    $('o-rmin').textContent = fmt(appState.rmin, 1) + ' el';
  });
  $('in-rmin').addEventListener('change', () => rebuildSim(INITIAL_PRE_STEPS));

  $('opt-keepouts').addEventListener('change', (e) => {
    appState.keepOuts = e.target.checked;
    rebuildSim(INITIAL_PRE_STEPS);
  });
  $('opt-energy').addEventListener('change', (e) => {
    appState.showEnergy = e.target.checked;
    syncReadouts();
    drawMain();
  });
  $('opt-isoline').addEventListener('change', (e) => {
    appState.showIsoline = e.target.checked;
    drawMain();
  });

  $('btn-export-svg').addEventListener('click', () => {
    if (!appState.sim) return;
    const svg = M.exportContourSvg(appState.sim);
    triggerDownload(`topo-${appState.preset}-${appState.mode}.svg`, svg, 'image/svg+xml;charset=utf-8');
  });
  $('btn-export-dxf').addEventListener('click', () => {
    if (!appState.sim) return;
    const dxf = M.exportContourDxf(appState.sim);
    triggerDownload(`topo-${appState.preset}-${appState.mode}.dxf`, dxf, 'application/dxf;charset=utf-8');
  });

  $('btn-matrix-run').addEventListener('click', () => {
    ensureMatrixComputed(true);
    drawMatrix();
  });

  $('in-billet').addEventListener('input', (e) => {
    appState.hybridBilletKg = Number(e.target.value);
    drawHybrid();
  });
  $('in-hsaved').addEventListener('input', (e) => {
    appState.hybridManualSaved = true;
    appState.hybridSavedPct = Number(e.target.value);
    drawHybrid();
  });

  $('btn-tour').addEventListener('click', openTour);
  $('tour-close').addEventListener('click', closeTour);
  $('tour-prev').addEventListener('click', () => {
    if (appState.tourIndex > 0) {
      appState.tourIndex -= 1;
      renderTourStop();
    }
  });
  $('tour-next').addEventListener('click', () => {
    if (appState.tourIndex < TOUR_STOPS.length - 1) {
      appState.tourIndex += 1;
      renderTourStop();
    } else {
      closeTour();
    }
  });

  // Keyboard shortcuts (Space, N, R, E) on Tab 1
  document.addEventListener('keydown', (e) => {
    if (appState.view !== 'optimizer') return;
    const tag = e.target && e.target.tagName ? e.target.tagName.toLowerCase() : '';
    if (tag === 'input' || tag === 'textarea' || tag === 'select') return;
    if (e.code === 'Space') {
      e.preventDefault();
      togglePlaying();
    } else if (e.key === 'n' || e.key === 'N') {
      e.preventDefault();
      stopPlaying();
      M.stepOptimizer(appState.sim);
      syncReadouts();
      drawMain();
      drawChart();
    } else if (e.key === 'r' || e.key === 'R') {
      e.preventDefault();
      rebuildSim(0);
    } else if (e.key === 'e' || e.key === 'E') {
      e.preventDefault();
      appState.showEnergy = !appState.showEnergy;
      $('opt-energy').checked = appState.showEnergy;
      syncReadouts();
      drawMain();
    }
  });

  // Pause animation automatically when tab is hidden
  document.addEventListener('visibilitychange', () => {
    if (document.hidden && appState.playing) stopPlaying();
  });

  // Redraw on viewport resize and webfont-load resize event
  window.addEventListener('resize', drawActiveView);

  // Initialize with a converged cantilever frame immediately ready on first paint
  appState.hybridBilletKg = defaultBilletMass(appState.preset);
  rebuildSim(INITIAL_PRE_STEPS);
})();
