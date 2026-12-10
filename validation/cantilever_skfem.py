#!/usr/bin/env python3
"""Phase 0 pipeline proof (this VM): cantilever vs Euler-Bernoulli theory.

Uses scikit-fem (established FEM library) ONLY to prove the validation
methodology on this machine, where CalculiX's prebuilt binary cannot run
(libgfortran.so.4 / GFORTRAN_7 missing). The production compute server
will run CalculiX; cantilever.py is the ccx version of the same case.

Units: mm, N, MPa. Beam L=100, b=h=10, E=70000, nu=0.33, P=100 N.
Theory: delta = P L^3/(3EI), sigma = PLc/I.
Mesh convergence: 3 resolutions, report tip deflection error trend.
"""
import numpy as np
from skfem import MeshHex, Basis, FacetBasis, ElementHex2, ElementVector, BilinearForm, LinearForm, asm, condense, solve
from skfem.helpers import sym_grad, ddot, eye, trace

L, b, h = 100.0, 10.0, 10.0
E, nu, P = 70000.0, 0.33, 100.0
mu = E / (2 * (1 + nu))
lam = E * nu / ((1 + nu) * (1 - 2 * nu))
I = b * h**3 / 12.0
delta_th = P * L**3 / (3 * E * I)
sigma_th = P * L * (h / 2) / I
print(f"Theory: tip delta={delta_th:.4f} mm, root sigma={sigma_th:.1f} MPa")

@BilinearForm
def elasticity(u, v, _):
    return 2 * mu * ddot(sym_grad(u), sym_grad(v)) + lam * trace(sym_grad(u)) * trace(sym_grad(v))

@LinearForm
def tip_load(v, _):
    # traction on x=L face: -z direction, total P over area b*h
    return -(P / (b * h)) * v[2]

for (nx, ny, nz) in [(10, 2, 2), (20, 4, 4), (40, 6, 6)]:
    m = MeshHex.init_tensor(np.linspace(0, L, nx + 1),
                            np.linspace(0, b, ny + 1),
                            np.linspace(0, h, nz + 1))
    basis = Basis(m, ElementVector(ElementHex2()))
    K = asm(elasticity, basis)
    # facets on x=L
    tip_facets = m.facets_satisfying(lambda x: np.isclose(x[0], L))
    fbasis = FacetBasis(m, ElementVector(ElementHex2()), facets=tip_facets)
    f = asm(tip_load, fbasis)
    # fixed DOFs: ALL dofs on x=0 face (nodal + edge + facet + interior of
    # the face). Fixing only corner nodes leaves Hex2 edge dofs free and
    # adds spurious root compliance -- caught in the first run (17% error).
    fixed_nodes = m.nodes_satisfying(lambda x: np.isclose(x[0], 0.0))
    root_facets = m.facets_satisfying(lambda x: np.isclose(x[0], 0.0))
    D = basis.get_dofs(facets=root_facets).all()
    u = solve(*condense(K, f, D=D))
    # tip nodes average uz (component 2 -> nodal_dofs row 2)
    tip_nodes = m.nodes_satisfying(lambda x: np.isclose(x[0], L))
    uz = u[basis.nodal_dofs[2, tip_nodes]]
    delta = abs(uz.mean())
    err = abs(delta - delta_th) / delta_th * 100
    # reaction balance: sum of K u - f over ALL fixed z DOFs (nodal+edge+
    # facet; vector DOFs are interleaved in triples, z = index % 3 == 2)
    # should equal +P. Summing only nodal DOFs undercounts -- caught in run 2.
    R = K @ u - f
    rz = R[D[D % 3 == 2]].sum()
    print(f"mesh {nx}x{ny}x{nz}: nodes={m.p.shape[1]} tip delta={delta:.4f} mm "
          f"err={err:.2f}%  reaction_z={rz:.2f} N (expect +{P:.0f})")
print("Note: Timoshenko shear correction for L/h=10 is only ~+0.8%, so a "
      "converged FEM result should land within ~1-2% of Euler-Bernoulli. "
      "Exact reaction balance is the other pass criterion.")
