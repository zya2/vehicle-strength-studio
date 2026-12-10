#!/usr/bin/env python3
"""Phase 0 validation #2: plate with central hole, stress concentration.

Quarter model (symmetry): domain [0,100]x[0,100] mm, hole radius 10 mm at
origin. Full plate would be 200x200, d/W=0.1. Uniaxial tension sigma0=10
MPa applied at x=100. Theory: Kt (gross-section basis) ~= 3.0 for d/W=0.1
(net-section Kt 2.72 / (1-d/W)); max sigma_xx at hole top (0, r).
Plane stress, P2 triangles, mesh from scipy Delaunay with rings around
the hole. Two resolutions; report Kt from max sigma_xx at quadrature
points near the hole boundary.
"""
import numpy as np
from scipy.spatial import Delaunay
from skfem import MeshTri, Basis, FacetBasis, ElementTriP2, ElementVector, BilinearForm, LinearForm, asm, condense, solve
from skfem.helpers import sym_grad, ddot, eye, trace

E, nu, sig0, r_hole, L = 70000.0, 0.33, 10.0, 10.0, 100.0
# plane-stress constitutive via modified lambda
mu = E / (2 * (1 + nu))
lam = E * nu / (1 - nu**2)  # plane stress effective (2D: lam_ps = E nu/(1-nu^2) used with trace form below is approx via standard 2D law)
# Use exact 2D plane-stress law: sigma = lam_ps*tr(eps) I + 2 mu eps with lam_ps = E*nu/((1+nu)(1-nu))
lam = E * nu / ((1 + nu) * (1 - nu))

@BilinearForm
def elasticity(u, v, _):
    return lam * trace(sym_grad(u)) * trace(sym_grad(v)) + 2 * mu * ddot(sym_grad(u), sym_grad(v))

@LinearForm
def traction(v, _):
    return sig0 * v[0]

def make_mesh(h_grid, ring_step_deg):
    pts = []
    # background grid
    xs = np.unique(np.append(np.arange(0, L + 1e-9, h_grid), L))
    for x in xs:
        for y in xs:
            if np.hypot(x, y) > r_hole + 0.4 * h_grid:
                pts.append((x, y))
    # rings around hole (quarter)
    for rr in [r_hole, r_hole + 1.5, r_hole + 3.5, r_hole + 7, r_hole + 13, r_hole + 22]:
        angs = np.deg2rad(np.arange(0, 90.1, ring_step_deg))
        for a in angs:
            pts.append((rr * np.cos(a), rr * np.sin(a)))
    pts = np.array(sorted(set((round(x, 6), round(y, 6)) for x, y in pts)))
    tri = Delaunay(pts)
    keep = []
    for s in tri.simplices:
        c = pts[s].mean(axis=0)
        if np.hypot(*c) < r_hole - 1e-9:
            continue
        # drop triangles crossing the hole boundary badly (centroid inside r+0.3 and a vertex far)
        if np.hypot(*c) < r_hole + 0.3 and max(np.hypot(*pts[s].T)) > r_hole + 4:
            continue
        keep.append(s)
    t = np.array(keep).T
    return MeshTri(pts.T.copy(), t.copy())

for (h_grid, step) in [(8.0, 9.0), (5.0, 6.0), (3.5, 4.5)]:
    m = make_mesh(h_grid, step)
    basis = Basis(m, ElementVector(ElementTriP2()))
    K = asm(elasticity, basis)
    right = m.facets_satisfying(lambda x: np.isclose(x[0], L))
    f = asm(traction, FacetBasis(m, ElementVector(ElementTriP2()), facets=right))
    # symmetry: ux=0 on x=0 (y>r), uy=0 on y=0 (x>r)
    left = m.facets_satisfying(lambda x: np.isclose(x[0], 0.0))
    bottom = m.facets_satisfying(lambda x: np.isclose(x[1], 0.0))
    D1 = basis.get_dofs(facets=left).nodal["u^1"] if False else None
    # nodal dofs rows: 0->ux, 1->uy for nodal; use get_dofs nodal_rows trick:
    d_left = basis.get_dofs(facets=left)
    d_bot = basis.get_dofs(facets=bottom)
    # all dofs are interleaved pairs (ux, uy): ux = even index within entity groups.
    # Safer: select by doflocs + component via nodal/edge/facet row structure is
    # messy; use component selection through basis.nodal_dofs for nodes and
    # additionally fix all dofs whose location lies on the symmetry lines for
    # the matching component using the (dof % 2) convention of ElementVector.
    all_left = d_left.all(); all_bot = d_bot.all()
    D = np.unique(np.concatenate([all_left[all_left % 2 == 0],
                                  all_bot[all_bot % 2 == 1]]))
    u = solve(*condense(K, f, D=D))
    # stress at quadrature points
    w = basis.interpolate(u)
    grad = w.grad  # (2,2, nqp, nelem) approx
    exx, eyy = grad[0, 0], grad[1, 1]
    sxx = lam * (exx + eyy) + 2 * mu * exx
    # quadrature point locations
    X = basis.global_coordinates()  # (2, nqp, nelem)
    rr = np.hypot(X[0], X[1])
    near = rr < r_hole + 3.0
    smax_near = sxx[near].max()
    smax_all = sxx.max()
    print(f"grid h={h_grid}: elems={m.t.shape[1]}  max sxx(near hole)={smax_near:.2f} MPa "
          f"Kt={smax_near/sig0:.3f}   max sxx(all)={smax_all:.2f}")
print("Theory: Kt(gross) ~ 3.0 for d/W=0.1 (net Kt 2.72). Pass: Kt within ~5% "
      "and rising toward theory under refinement.")
