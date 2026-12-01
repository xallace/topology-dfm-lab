# Topology Optimization & DfM Lab

Interactive 2D **Bilinear Q4 Plane-Stress FEA** and **SIMP Topology Optimization** workbench with embedded **Design for Manufacturing (DfM)** constraints, marching-squares CAD exports, and hybrid CNC workflow economics.

Part of the [xallace.github.io](https://xallace.github.io/#simulations) engineering portfolio (Design Freeze v1.0, `ochre` accent).

## Features

- **Exact Bilinear Q4 Plane-Stress FEA (`model.js`):** Closed-form symmetric 8×8 element stiffness matrix (Sigmund 2001), warm-started matrix-free Jacobi-preconditioned Conjugate Gradient (PCG) solver with banded Cholesky refinement, cross-checked against exact dense Gaussian elimination.
- **4 Mechanical Presets:** Mounting Bracket (Cantilever), Half MBB Beam, L-Bracket Bellcrank (15×15 passive void cutout), and Portal / Bridge Arch, each with toggleable CNC datum keep-out pads.
- **5 Live DfM Constraint Modes:**
  1. **Unconstrained SIMP** — minimum-compliance baseline with linear cone sensitivity filter (`r_min`).
  2. **DfAM 45° Overhang** — bottom-up build-plate support filter + 2D support-cone sensitivity pooling (0 overhang violations >45°).
  3. **Single-Pull Cast (+Y Draw)** — column monotonicity + PAVA isotonic sensitivity pooling (0 single-pull undercuts, 0 internal voids).
  4. **Split-Mold Cast (Mid Parting)** — two-piece cope/drag parting plane monotonicity (0 split-mold undercuts, 0 internal voids).
  5. **Y-Symmetric Rib** — exact top-bottom mirror symmetry.
- **DfM 4-Way Matrix (Tab 2):** Side-by-side 2×2 comparison and quantitative stiffness tax (`+% ΔC`) table across all four manufacturing modes.
- **CNC Hybrid Workflow (Tab 3):** Three-stage engineering pipeline (`Raw Envelope & Keep-Outs` → `Near-Net ρ = 0.5 Blank` → `Finish CNC Datum A & H7 Bores`) plus interactive Buy-to-Fly and material waste comparison.
- **CAD Print & Vector Exports:** Marching-squares `ρ = 0.5` watertight outline export to monochrome ISO 128 print `.svg` and millimeter-scaled AutoCAD R12 `.dxf`.

## Local Run & Verification

```bash
# Run the 18 mathematical, FEA, SIMP, DfM, and export verification checks
node tests/verify.mjs

# Start local preview server (maps /fonts/ and /design/ from sibling xallace.github.io clone)
node tests/serve.mjs 4173
```

## References

- O. Sigmund (2001), *A 99 line topology optimization code written in Matlab*, Structural and Multidisciplinary Optimization 21, 120–127.
- M. P. Bendsøe & O. Sigmund (2003), *Topology Optimization: Theory, Methods and Applications*, Springer.
- M. Langelaar (2016), *An additive manufacturing filter for topology optimization of print-ready designs*, Structural and Multidisciplinary Optimization 55, 871–883.
- B. Klein (2005), *FEM: Grundlagen und Anwendungen der Finite-Element-Methode*.
- G. P. Nikishkov (2006), *Introduction to the Finite Element Method*.
