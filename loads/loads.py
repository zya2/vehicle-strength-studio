#!/usr/bin/env python3
"""Vehicle load-case -> suspension link-force prototype (Phase 2 seed).

Chain implemented here (the part a generic FEM solver does NOT give you):
  vehicle params -> per-wheel contact-patch forces (with load transfer)
  -> corner-assembly equilibrium (6 eq) -> axial force in each of 6 legs
  -> LCA / UCA free-body -> ball-joint reactions on the upright
  -> upright equilibrium self-check (residual must be ~0)

Coordinates: origin at wheel centre, x forward, y outboard (left wheel),
z up. Units: mm, N. Leg force sign: + = tension (leg pulls corner inboard).

This is a *prototype with sample FSAE-class numbers*. Every parameter is an
input; defaults below are placeholders to be replaced by the real car's
measured values (mass, CG height, hardpoints) before any ordering decision.
"""
import numpy as np

G = 9.80665

# ---------------- vehicle parameters (SAMPLE: FSAE class) ----------------
VEH = dict(
    mass_kg=290.0,          # incl. driver
    front_frac=0.47,        # static front axle share
    cg_height_mm=260.0,
    wheelbase_mm=1550.0,
    track_front_mm=1220.0,
    track_rear_mm=1180.0,
    tire_radius_mm=230.0,   # loaded radius, 10-inch class
    roll_share_front=0.55,  # share of lateral load transfer taken at front
    brake_bias_front=0.65,  # share of braking force at front axle
    mu_tire=1.6,            # friction-ellipse limit for sanity check
)

# ---------------- corner hardpoints (SAMPLE front-left, DWB+pushrod) ----
UBJ = np.array([10.0, -25.0, 105.0])
LBJ = np.array([10.0, -25.0, -105.0])
TR_OUT = np.array([-95.0, -35.0, 10.0])
PR_LCA = np.array([0.0, -180.0, -85.0])     # pushrod pickup on LCA
CP = np.array([0.0, 0.0, -VEH["tire_radius_mm"]])  # contact patch

LEGS = [  # (name, application point on corner assembly, chassis point)
    ("UCA_front", UBJ,    np.array([120.0, -320.0, 140.0])),
    ("UCA_rear",  UBJ,    np.array([-120.0, -320.0, 140.0])),
    ("LCA_front", LBJ,    np.array([130.0, -330.0, -60.0])),
    ("LCA_rear",  LBJ,    np.array([-130.0, -330.0, -60.0])),
    ("TieRod",    TR_OUT, np.array([-95.0, -300.0, 20.0])),
    ("Pushrod",   PR_LCA, np.array([-30.0, -140.0, 190.0])),
]

def leg_unit(app, chassis):
    v = chassis - app
    return v / np.linalg.norm(v)

def solve_corner(F_cp, M_cp):
    """F_cp, M_cp: force/moment exerted by road+brake on wheel assembly.

    Unknowns (8): UBJ reaction on upright (3), LBJ reaction on upright (3),
    tie-rod axial (1), pushrod axial (1).
    Equations (8): upright force (3) + moment (3), plus one hinge-axis
    moment equation per A-arm. An A-arm on two free chassis hinges cannot
    react a moment about its hinge axis, which is the extra condition that
    makes the corner statically determinate. (Treating the four arm legs
    as independent two-force members instead leaves a large moment
    residual -- caught in the first prototype run.)
    """
    u_tr = leg_unit(TR_OUT, LEGS[4][2])
    u_pr = leg_unit(PR_LCA, LEGS[5][2])
    # hinge axes
    Pu = LEGS[0][2]; au = LEGS[1][2] - LEGS[0][2]; au /= np.linalg.norm(au)
    Pl = LEGS[2][2]; al = LEGS[3][2] - LEGS[2][2]; al /= np.linalg.norm(al)

    A = np.zeros((8, 8)); rhs = np.zeros(8)
    # unknowns x = [UBJ(3), LBJ(3), F_tr, F_pr]
    # upright force balance
    A[0:3, 0:3] = np.eye(3); A[0:3, 3:6] = np.eye(3); A[0:3, 6] = u_tr
    rhs[0:3] = -F_cp
    # upright moment balance about wheel centre
    def skew(r):
        return np.array([[0, -r[2], r[1]], [r[2], 0, -r[0]], [-r[1], r[0], 0]])
    A[3:6, 0:3] = skew(UBJ); A[3:6, 3:6] = skew(LBJ); A[3:6, 6] = np.cross(TR_OUT, u_tr)
    rhs[3:6] = -(np.cross(CP, F_cp) + M_cp)
    # UCA hinge-axis moment: au . ((UBJ-Pu) x (-UBJ_on_upright)) = 0
    A[6, 0:3] = -np.cross(UBJ - Pu, au) * -1  # au.((r)xF) = F.(au x r) -> coeff = au x r, sign below
    A[6, 0:3] = np.cross(au, UBJ - Pu) * -1
    # LCA hinge-axis moment: al . ((LBJ-Pl) x (-LBJ_on_upright)
    #                              + (PR-Pl) x (F_pr*u_pr)) = 0
    A[7, 3:6] = np.cross(al, LBJ - Pl) * -1
    A[7, 7] = np.dot(al, np.cross(PR_LCA - Pl, u_pr))
    x = np.linalg.solve(A, rhs)
    assert np.max(np.abs(A @ x - rhs)) < 1e-6
    UBJ_up, LBJ_up = x[0:3], x[3:6]
    F_tr, F_pr = x[6], x[7]

    # Arm-tube forces from each arm's own free body: chassis pivot
    # reactions (2 components perpendicular to hinge axis per pivot, plus
    # one axial thrust) from force+moment balance. Tube axial force is the
    # pivot reaction's component along the tube; the remainder is tube
    # bending/shear and is reported separately (a welded A-arm tube is not
    # a pure two-force member once a pushrod lands on it).
    def arm_tube_forces(B, F_B_on_arm, P1, P2, extra):
        a = P2 - P1; a /= np.linalg.norm(a)
        n1 = np.cross(a, [0, 0, 1.0]);
        if np.linalg.norm(n1) < 1e-6: n1 = np.cross(a, [0, 1.0, 0])
        n1 /= np.linalg.norm(n1); n2 = np.cross(a, n1)
        # unknowns [a1,b1 (R1), a2,b2 (R2), thrust]
        M = np.zeros((6, 5)); r = np.zeros(6)
        cols = [n1, n2, n1, n2, a]
        pts = [P1, P1, P2, P2, P1]
        for j in range(5):
            M[0:3, j] = cols[j]
            M[3:6, j] = np.cross(pts[j] - P1, cols[j])
        Fext = F_B_on_arm + sum(f for _, f in extra)
        Mext = np.cross(B - P1, F_B_on_arm) + sum(np.cross(p - P1, f) for p, f in extra)
        r[0:3] = -Fext; r[3:6] = -Mext
        sol, *_ = np.linalg.lstsq(M, r, rcond=None)
        assert np.max(np.abs(M @ sol - r)) < 1e-6, np.max(np.abs(M @ sol - r))
        R1 = sol[0] * n1 + sol[1] * n2 + sol[4] * a
        R2 = sol[2] * n1 + sol[3] * n2
        out = []
        for R, P in [(R1, P1), (R2, P2)]:
            u = leg_unit(B, P)
            ax_f = float(np.dot(R, u))
            trans = float(np.linalg.norm(R - ax_f * u))
            out.append((ax_f, trans))
        return out
    uca = arm_tube_forces(UBJ, -UBJ_up, LEGS[0][2], LEGS[1][2], [])
    lca = arm_tube_forces(LBJ, -LBJ_up, LEGS[2][2], LEGS[3][2],
                          [(PR_LCA, F_pr * u_pr)])
    F_leg = np.array([uca[0][0], uca[1][0], lca[0][0], lca[1][0], F_tr, F_pr])
    F_trans = np.array([uca[0][1], uca[1][1], lca[0][1], lca[1][1], 0.0, 0.0])

    # self-checks: full upright equilibrium incl. moments
    F_up = F_cp + UBJ_up + LBJ_up + F_tr * u_tr
    M_up = (np.cross(CP, F_cp) + M_cp + np.cross(UBJ, UBJ_up) +
            np.cross(LBJ, LBJ_up) + np.cross(TR_OUT, F_tr * u_tr))
    mom_lca = np.array([np.dot(al, np.cross(LBJ - Pl, -LBJ_up) +
                               np.cross(PR_LCA - Pl, F_pr * u_pr))])
    return F_leg, UBJ_up, LBJ_up, F_tr * u_tr, F_up, M_up, mom_lca, F_trans

# ---------------- wheel loads from vehicle accelerations ----------------
def wheel_loads(ax_g, ay_g, bump_g=1.0, front=True, outside=True):
    """Contact-patch force on one wheel. Simplified rigid-body transfer:
    lateral transfer split by roll_share, longitudinal by CG height.
    Tire load sensitivity and aero are NOT modelled (documented limit)."""
    m, h = VEH["mass_kg"], VEH["cg_height_mm"]
    wb = VEH["wheelbase_mm"]
    track = VEH["track_front_mm"] if front else VEH["track_rear_mm"]
    share = VEH["roll_share_front"] if front else 1 - VEH["roll_share_front"]
    axle_static = m * G * (VEH["front_frac"] if front else 1 - VEH["front_frac"])
    Fz = axle_static / 2
    # longitudinal transfer (braking ax_g<0 moves load forward)
    dFz_long_axle = -ax_g * m * G * h / wb
    Fz += (dFz_long_axle / 2) if front else (-dFz_long_axle / 2)
    # lateral transfer: outside wheel gains
    dFz_lat = share * abs(ay_g) * m * G * h / track
    Fz += dFz_lat if outside else -dFz_lat
    Fz *= bump_g
    # lateral force proportional to vertical load (equal mu utilisation)
    Fy = -np.sign(ay_g) * abs(ay_g) * Fz / bump_g * bump_g if ay_g else 0.0
    Fy = -ay_g * Fz  # ay_g>0 = turning left, road pushes wheel +y? sign: see note
    # NOTE sign convention: ay_g>0 cornering such that this (left) wheel is
    # the OUTSIDE wheel; road exerts Fy in +y (toward turn centre is -y for
    # left wheel in a right turn). We report magnitudes with a fixed sign:
    Fy = abs(ay_g) * Fz
    # longitudinal force
    bias = VEH["brake_bias_front"] if front else 1 - VEH["brake_bias_front"]
    Fx = ax_g * m * G * bias / 2
    return np.array([Fx, Fy, Fz])

CASES = [
    ("LC1 cornering 1.6g (FL outside)", 0.0, 1.6, 1.0),
    ("LC2 braking 1.5g (FL)", -1.5, 0.0, 1.0),
    ("LC3 bump 3g (FL)", 0.0, 0.0, 3.0),
    ("LC4 brake+corner 1.2/1.2g (FL out)", -1.2, 1.2, 1.0),
    ("LC5 kerb strike diag (FL)", -0.8, 0.8, 2.0),
]

if __name__ == "__main__":
    print("Sample vehicle:", VEH)
    print("Static FL wheel load: "
          f"{VEH['mass_kg']*G*VEH['front_frac']/2:.0f} N\n")
    for name, ax, ay, bump in CASES:
        F_cp = wheel_loads(ax, ay, bump, front=True, outside=True)
        # brake torque about wheel spin axis (y): Fx * tire radius
        M_cp = np.array([0.0, -F_cp[0] * VEH["tire_radius_mm"], 0.0])
        mu_used = np.hypot(F_cp[0], F_cp[1]) / F_cp[2] if F_cp[2] > 0 else 0
        F_leg, ubj, lbj, tr, F_up, M_up, mom_lca, F_trans = solve_corner(F_cp, M_cp)
        print(f"== {name}")
        print(f"   contact Fx,Fy,Fz = {F_cp[0]:8.0f} {F_cp[1]:8.0f} {F_cp[2]:8.0f} N"
              f"   mu_used={mu_used:.2f} (limit {VEH['mu_tire']})"
              + ("  <-- EXCEEDS friction ellipse" if mu_used > VEH["mu_tire"] else ""))
        for (lname, _, _), f, ft in zip(LEGS, F_leg, F_trans):
            extra = f"  tube transverse={ft:.0f} N" if ft > 1 else ""
            print(f"   {lname:10s} {f:9.0f} N  ({'tension' if f>0 else 'compression'}){extra}")
        print(f"   UBJ on upright = [{ubj[0]:7.0f} {ubj[1]:7.0f} {ubj[2]:7.0f}] N")
        print(f"   LBJ on upright = [{lbj[0]:7.0f} {lbj[1]:7.0f} {lbj[2]:7.0f}] N")
        print(f"   upright eq. residual F={np.max(np.abs(F_up)):.2e} N, "
              f"M={np.max(np.abs(M_up)):.2e} Nmm; LCA moment resid={np.max(np.abs(mom_lca)):.0f} Nmm")
        if F_cp[0] != 0:
            print(f"   brake torque = {abs(M_cp[1])/1000:.0f} Nm -> caliper force "
                  f"@r=90mm = {abs(M_cp[1])/90:.0f} N")
        print()
