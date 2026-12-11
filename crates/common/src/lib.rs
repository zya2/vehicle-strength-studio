//! Shared protocol types and load-case mathematics for vehicle-strength-studio.
//!
//! The load math is a faithful port of `loads/loads.py` (the validated Python
//! prototype): vehicle parameters -> per-wheel contact-patch forces with load
//! transfer -> 8-equation corner equilibrium (upright force/moment balance plus
//! one hinge-axis moment condition per A-arm) -> link forces and ball-joint
//! reactions. Unit tests pin the results to the Python sample output.
//!
//! Coordinates: origin at wheel centre, x forward, y outboard (left wheel),
//! z up. Units: mm, N, MPa. Leg force sign: + = tension.

use serde::{Deserialize, Serialize};

pub const G: f64 = 9.80665;
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// Wire protocol version between client and server. The API is HTTP + JSON,
/// so any OS combination (e.g. Linux server + Windows client) works as long
/// as both sides speak the same protocol version. Bump this only when the
/// JSON shapes change incompatibly.
pub const PROTOCOL_VERSION: u32 = 1;

// ---------------------------------------------------------------------------
// Small 3-vector helpers (plain arrays keep dependencies minimal)
// ---------------------------------------------------------------------------
pub type Vec3 = [f64; 3];

fn add(a: Vec3, b: Vec3) -> Vec3 { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
fn sub(a: Vec3, b: Vec3) -> Vec3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn neg(a: Vec3) -> Vec3 { [-a[0], -a[1], -a[2]] }
fn scale(a: Vec3, s: f64) -> Vec3 { [a[0] * s, a[1] * s, a[2] * s] }
fn dot(a: Vec3, b: Vec3) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm(a: Vec3) -> f64 { dot(a, a).sqrt() }
fn unit(a: Vec3) -> Vec3 { scale(a, 1.0 / norm(a)) }
fn leg_unit(app: Vec3, chassis: Vec3) -> Vec3 { unit(sub(chassis, app)) }

/// Solve a dense linear system A x = b (n <= 8 here) by Gaussian elimination
/// with partial pivoting. Returns None if singular.
fn solve_linear(a_in: &[[f64; 8]; 8], b_in: &[f64; 8], n: usize) -> Option<Vec<f64>> {
    let mut a = [[0.0f64; 9]; 8];
    for i in 0..n {
        for j in 0..n { a[i][j] = a_in[i][j]; }
        a[i][n] = b_in[i];
    }
    for col in 0..n {
        let mut piv = col;
        for r in col + 1..n {
            if a[r][col].abs() > a[piv][col].abs() { piv = r; }
        }
        if a[piv][col].abs() < 1e-12 { return None; }
        if piv != col { a.swap(piv, col); }
        let d = a[col][col];
        for r in 0..n {
            if r == col { continue; }
            let f = a[r][col] / d;
            if f != 0.0 {
                for c in col..=n { a[r][c] -= f * a[col][c]; }
            }
        }
    }
    Some((0..n).map(|i| a[i][n] / a[i][i]).collect())
}

/// Least-squares solve for the 6x5 arm system via normal equations (5x5).
/// The system is consistent by construction (hinge-axis moment row is
/// dependent), so the normal-equation solution reproduces it exactly.
fn solve_arm(m: &[[f64; 5]; 6], r: &[f64; 6]) -> Option<[f64; 5]> {
    let mut ata = [[0.0f64; 8]; 8];
    let mut atb = [0.0f64; 8];
    for i in 0..5 {
        for j in 0..5 {
            ata[i][j] = (0..6).map(|k| m[k][i] * m[k][j]).sum();
        }
        atb[i] = (0..6).map(|k| m[k][i] * r[k]).sum();
    }
    let x = solve_linear(&ata, &atb, 5)?;
    Some([x[0], x[1], x[2], x[3], x[4]])
}

// ---------------------------------------------------------------------------
// Vehicle / geometry inputs
// ---------------------------------------------------------------------------
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct VehicleParams {
    pub mass_kg: f64,
    pub front_frac: f64,
    pub cg_height_mm: f64,
    pub wheelbase_mm: f64,
    pub track_front_mm: f64,
    pub track_rear_mm: f64,
    pub tire_radius_mm: f64,
    pub roll_share_front: f64,
    pub brake_bias_front: f64,
    pub mu_tire: f64,
}

impl Default for VehicleParams {
    /// Sample FSAE-class values (same as the Python prototype). Replace with
    /// measured values of the real car before any ordering decision.
    fn default() -> Self {
        Self {
            mass_kg: 290.0,
            front_frac: 0.47,
            cg_height_mm: 260.0,
            wheelbase_mm: 1550.0,
            track_front_mm: 1220.0,
            track_rear_mm: 1180.0,
            tire_radius_mm: 230.0,
            roll_share_front: 0.55,
            brake_bias_front: 0.65,
            mu_tire: 1.6,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct Hardpoints {
    pub ubj: Vec3,
    pub lbj: Vec3,
    pub tie_rod_outer: Vec3,
    pub pushrod_lca: Vec3,
    pub uca_front_chassis: Vec3,
    pub uca_rear_chassis: Vec3,
    pub lca_front_chassis: Vec3,
    pub lca_rear_chassis: Vec3,
    pub tie_rod_chassis: Vec3,
    pub pushrod_chassis: Vec3,
}

impl Default for Hardpoints {
    /// Sample front-left double-wishbone + pushrod geometry (Python prototype).
    fn default() -> Self {
        Self {
            ubj: [10.0, -25.0, 105.0],
            lbj: [10.0, -25.0, -105.0],
            tie_rod_outer: [-95.0, -35.0, 10.0],
            pushrod_lca: [0.0, -180.0, -85.0],
            uca_front_chassis: [120.0, -320.0, 140.0],
            uca_rear_chassis: [-120.0, -320.0, 140.0],
            lca_front_chassis: [130.0, -330.0, -60.0],
            lca_rear_chassis: [-130.0, -330.0, -60.0],
            tie_rod_chassis: [-95.0, -300.0, 20.0],
            pushrod_chassis: [-30.0, -140.0, 190.0],
        }
    }
}

// ---------------------------------------------------------------------------
// Load cases
// ---------------------------------------------------------------------------
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoadCase {
    pub id: String,
    pub name: String,
    pub ax_g: f64,
    pub ay_g: f64,
    pub bump_g: f64,
    pub front: bool,
    pub outside: bool,
}

pub fn preset_cases() -> Vec<LoadCase> {
    vec![
        LoadCase { id: "LC1".into(), name: "LC1 cornering 1.6g (FL outside)".into(), ax_g: 0.0, ay_g: 1.6, bump_g: 1.0, front: true, outside: true },
        LoadCase { id: "LC2".into(), name: "LC2 braking 1.5g (FL)".into(), ax_g: -1.5, ay_g: 0.0, bump_g: 1.0, front: true, outside: true },
        LoadCase { id: "LC3".into(), name: "LC3 bump 3g (FL)".into(), ax_g: 0.0, ay_g: 0.0, bump_g: 3.0, front: true, outside: true },
        LoadCase { id: "LC4".into(), name: "LC4 brake+corner 1.2/1.2g (FL out)".into(), ax_g: -1.2, ay_g: 1.2, bump_g: 1.0, front: true, outside: true },
        LoadCase { id: "LC5".into(), name: "LC5 kerb strike diag (FL)".into(), ax_g: -0.8, ay_g: 0.8, bump_g: 2.0, front: true, outside: true },
    ]
}

/// Contact-patch force on one wheel with rigid-body load transfer.
/// Tire load sensitivity and aero are NOT modelled (documented limit).
pub fn wheel_loads(v: &VehicleParams, case: &LoadCase) -> Vec3 {
    let m = v.mass_kg;
    let h = v.cg_height_mm;
    let track = if case.front { v.track_front_mm } else { v.track_rear_mm };
    let share = if case.front { v.roll_share_front } else { 1.0 - v.roll_share_front };
    let axle_static = m * G * if case.front { v.front_frac } else { 1.0 - v.front_frac };
    let mut fz = axle_static / 2.0;
    let dfz_long_axle = -case.ax_g * m * G * h / v.wheelbase_mm;
    fz += if case.front { dfz_long_axle / 2.0 } else { -dfz_long_axle / 2.0 };
    let dfz_lat = share * case.ay_g.abs() * m * G * h / track;
    fz += if case.outside { dfz_lat } else { -dfz_lat };
    fz *= case.bump_g;
    let fy = case.ay_g.abs() * fz;
    let bias = if case.front { v.brake_bias_front } else { 1.0 - v.brake_bias_front };
    let fx = case.ax_g * m * G * bias / 2.0;
    [fx, fy, fz]
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LegForce {
    pub name: String,
    pub axial_n: f64,
    pub transverse_n: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LoadCaseResult {
    pub case_id: String,
    pub case_name: String,
    pub contact_n: Vec3,
    pub mu_used: f64,
    pub mu_limit: f64,
    pub mu_exceeded: bool,
    pub legs: Vec<LegForce>,
    pub ubj_on_upright_n: Vec3,
    pub lbj_on_upright_n: Vec3,
    pub tie_rod_on_upright_n: Vec3,
    pub brake_torque_nm: f64,
    pub caliper_force_n_at_90mm: f64,
    pub residual_force_n: f64,
    pub residual_moment_nmm: f64,
}

fn arm_tube_forces(
    b: Vec3,
    f_b_on_arm: Vec3,
    p1: Vec3,
    p2: Vec3,
    extra: &[(Vec3, Vec3)],
) -> Option<[(f64, f64); 2]> {
    let a = unit(sub(p2, p1));
    let mut n1 = cross(a, [0.0, 0.0, 1.0]);
    if norm(n1) < 1e-6 { n1 = cross(a, [0.0, 1.0, 0.0]); }
    n1 = unit(n1);
    let n2 = cross(a, n1);
    let cols = [n1, n2, n1, n2, a];
    let pts = [p1, p1, p2, p2, p1];
    let mut m = [[0.0f64; 5]; 6];
    for j in 0..5 {
        m[0][j] = cols[j][0]; m[1][j] = cols[j][1]; m[2][j] = cols[j][2];
        let mo = cross(sub(pts[j], p1), cols[j]);
        m[3][j] = mo[0]; m[4][j] = mo[1]; m[5][j] = mo[2];
    }
    let mut fext = f_b_on_arm;
    let mut mext = cross(sub(b, p1), f_b_on_arm);
    for (p, f) in extra {
        fext = add(fext, *f);
        mext = add(mext, cross(sub(*p, p1), *f));
    }
    let r = [-fext[0], -fext[1], -fext[2], -mext[0], -mext[1], -mext[2]];
    let sol = solve_arm(&m, &r)?;
    // verify consistency (residual must be ~0)
    for i in 0..6 {
        let s: f64 = (0..5).map(|j| m[i][j] * sol[j]).sum();
        if (s - r[i]).abs() > 1e-4 { return None; }
    }
    let r1 = add(add(scale(n1, sol[0]), scale(n2, sol[1])), scale(a, sol[4]));
    let r2 = add(scale(n1, sol[2]), scale(n2, sol[3]));
    let mut out = [(0.0, 0.0); 2];
    for (i, (rr, p)) in [(r1, p1), (r2, p2)].iter().enumerate() {
        let u = leg_unit(b, *p);
        let ax = dot(*rr, u);
        let trans = norm(sub(*rr, scale(u, ax)));
        out[i] = (ax, trans);
    }
    Some(out)
}

/// Full load-case computation. Returns Err with a message on singular geometry.
pub fn compute_load_case(
    v: &VehicleParams,
    hp: &Hardpoints,
    case: &LoadCase,
) -> Result<LoadCaseResult, String> {
    let f_cp = wheel_loads(v, case);
    let cp: Vec3 = [0.0, 0.0, -v.tire_radius_mm];
    // Brake-torque transmission is already inside cross(cp, f_cp): its
    // y-component (-Fx*R) is the caliper torque reaction on the upright,
    // and its x-component is the bearing overturning couple. Adding a
    // separate m_cp term double-counted the brake torque (fixed
    // 2026-12-11 after the MacPherson FEM reaction-moment cross-check).
    let brake_torque_nmm = (f_cp[0] * v.tire_radius_mm).abs();

    let u_tr = leg_unit(hp.tie_rod_outer, hp.tie_rod_chassis);
    let u_pr = leg_unit(hp.pushrod_lca, hp.pushrod_chassis);
    let pu = hp.uca_front_chassis;
    let au = unit(sub(hp.uca_rear_chassis, hp.uca_front_chassis));
    let pl = hp.lca_front_chassis;
    let al = unit(sub(hp.lca_rear_chassis, hp.lca_front_chassis));

    // Unknowns x = [UBJ(3), LBJ(3), F_tr, F_pr]; 8 equations.
    let mut a = [[0.0f64; 8]; 8];
    let mut rhs = [0.0f64; 8];
    for i in 0..3 {
        a[i][i] = 1.0;
        a[i][3 + i] = 1.0;
        a[i][6] = u_tr[i];
        rhs[i] = -f_cp[i];
    }
    let skew = |r: Vec3| -> [[f64; 3]; 3] {
        [[0.0, -r[2], r[1]], [r[2], 0.0, -r[0]], [-r[1], r[0], 0.0]]
    };
    let su = skew(hp.ubj);
    let sl = skew(hp.lbj);
    let tr_m = cross(hp.tie_rod_outer, u_tr);
    let mom_rhs = neg(cross(cp, f_cp));
    for i in 0..3 {
        for j in 0..3 {
            a[3 + i][j] = su[i][j];
            a[3 + i][3 + j] = sl[i][j];
        }
        a[3 + i][6] = tr_m[i];
        rhs[3 + i] = mom_rhs[i];
    }
    let c_u = scale(cross(au, sub(hp.ubj, pu)), -1.0);
    a[6][0] = c_u[0]; a[6][1] = c_u[1]; a[6][2] = c_u[2];
    let c_l = scale(cross(al, sub(hp.lbj, pl)), -1.0);
    a[7][3] = c_l[0]; a[7][4] = c_l[1]; a[7][5] = c_l[2];
    a[7][7] = dot(al, cross(sub(hp.pushrod_lca, pl), u_pr));

    let x = solve_linear(&a, &rhs, 8).ok_or("singular corner geometry (8x8 solve failed)")?;
    let ubj_up: Vec3 = [x[0], x[1], x[2]];
    let lbj_up: Vec3 = [x[3], x[4], x[5]];
    let f_tr = x[6];
    let f_pr = x[7];

    let uca = arm_tube_forces(hp.ubj, neg(ubj_up), hp.uca_front_chassis, hp.uca_rear_chassis, &[])
        .ok_or("UCA free-body solve failed")?;
    let lca = arm_tube_forces(
        hp.lbj,
        neg(lbj_up),
        hp.lca_front_chassis,
        hp.lca_rear_chassis,
        &[(hp.pushrod_lca, scale(u_pr, f_pr))],
    )
    .ok_or("LCA free-body solve failed")?;

    let legs = vec![
        LegForce { name: "UCA_front".into(), axial_n: uca[0].0, transverse_n: uca[0].1 },
        LegForce { name: "UCA_rear".into(), axial_n: uca[1].0, transverse_n: uca[1].1 },
        LegForce { name: "LCA_front".into(), axial_n: lca[0].0, transverse_n: lca[0].1 },
        LegForce { name: "LCA_rear".into(), axial_n: lca[1].0, transverse_n: lca[1].1 },
        LegForce { name: "TieRod".into(), axial_n: f_tr, transverse_n: 0.0 },
        LegForce { name: "Pushrod".into(), axial_n: f_pr, transverse_n: 0.0 },
    ];

    let tr_vec = scale(u_tr, f_tr);
    let f_up = add(add(f_cp, ubj_up), add(lbj_up, tr_vec));
    let m_up = add(
        cross(cp, f_cp),
        add(cross(hp.ubj, ubj_up), add(cross(hp.lbj, lbj_up), cross(hp.tie_rod_outer, tr_vec))),
    );
    let residual_force = f_up.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    let residual_moment = m_up.iter().fold(0.0f64, |m, v| m.max(v.abs()));

    let mu_used = if f_cp[2] > 0.0 {
        (f_cp[0] * f_cp[0] + f_cp[1] * f_cp[1]).sqrt() / f_cp[2]
    } else {
        0.0
    };

    Ok(LoadCaseResult {
        case_id: case.id.clone(),
        case_name: case.name.clone(),
        contact_n: f_cp,
        mu_used,
        mu_limit: v.mu_tire,
        mu_exceeded: mu_used > v.mu_tire,
        legs,
        ubj_on_upright_n: ubj_up,
        lbj_on_upright_n: lbj_up,
        tie_rod_on_upright_n: tr_vec,
        brake_torque_nm: brake_torque_nmm / 1000.0,
        caliper_force_n_at_90mm: brake_torque_nmm / 90.0,
        residual_force_n: residual_force,
        residual_moment_nmm: residual_moment,
    })
}

// ---------------------------------------------------------------------------
// Cantilever validation case (C3D20 .inp generation + theory)
// ---------------------------------------------------------------------------
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct CantileverParams {
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub threads: Option<usize>,
}

impl Default for CantileverParams {
    fn default() -> Self { Self { nx: 20, ny: 4, nz: 4, threads: None } }
}

pub const CANT_L: f64 = 100.0;
pub const CANT_B: f64 = 10.0;
pub const CANT_H: f64 = 10.0;
pub const CANT_E: f64 = 70000.0;
pub const CANT_NU: f64 = 0.33;
pub const CANT_P: f64 = 100.0;

pub fn cantilever_theory_delta_mm() -> f64 {
    let i = CANT_B * CANT_H.powi(3) / 12.0;
    CANT_P * CANT_L.powi(3) / (3.0 * CANT_E * i)
}

/// Generate the CalculiX .inp text for the cantilever validation case.
/// Returns (inp_text, node_count, element_count).
pub fn cantilever_inp(p: &CantileverParams) -> (String, usize, usize) {
    use std::collections::HashMap;
    let (nx, ny, nz) = (p.nx, p.ny, p.nz);
    let nid = |i: usize, j: usize, k: usize| 1 + i + (nx + 1) * j + (nx + 1) * (ny + 1) * k;
    let mut nodes: HashMap<usize, Vec3> = HashMap::new();
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                nodes.insert(nid(i, j, k), [
                    CANT_L * i as f64 / nx as f64,
                    CANT_B * j as f64 / ny as f64,
                    CANT_H * k as f64 / nz as f64,
                ]);
            }
        }
    }
    let corners = [(0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1)];
    let edges = [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)];
    let mut mid: HashMap<(usize, usize), usize> = HashMap::new();
    let mut next_id = *nodes.keys().max().unwrap() + 1;
    let mut elems: Vec<(usize, Vec<usize>)> = Vec::new();
    let mut eid = 1usize;
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let cs: Vec<usize> = corners.iter().map(|(di, dj, dk)| nid(i + di, j + dj, k + dk)).collect();
                let mut ms = Vec::new();
                for (ea, eb) in edges.iter() {
                    let (a, b) = (cs[*ea], cs[*eb]);
                    let key = (a.min(b), a.max(b));
                    let id = *mid.entry(key).or_insert_with(|| {
                        let pa = nodes[&a];
                        let pb = nodes[&b];
                        let id = next_id;
                        next_id += 1;
                        nodes.insert(id, [(pa[0]+pb[0])/2.0, (pa[1]+pb[1])/2.0, (pa[2]+pb[2])/2.0]);
                        id
                    });
                    ms.push(id);
                }
                let mut all = cs.clone();
                all.extend(ms);
                elems.push((eid, all));
                eid += 1;
            }
        }
    }
    let mut fixed: Vec<usize> = nodes.iter().filter(|(_, p)| p[0] == 0.0).map(|(n, _)| *n).collect();
    fixed.sort_unstable();
    let mut tip: Vec<usize> = nodes.iter().filter(|(_, p)| p[0] == CANT_L).map(|(n, _)| *n).collect();
    tip.sort_unstable();
    let load_per = -CANT_P / tip.len() as f64;

    let mut s = String::new();
    s.push_str("*HEADING\nCantilever validation\n*NODE, NSET=ALL\n");
    let mut ids: Vec<usize> = nodes.keys().copied().collect();
    ids.sort_unstable();
    for n in &ids {
        let p = nodes[n];
        s.push_str(&format!("{}, {:.6}, {:.6}, {:.6}\n", n, p[0], p[1], p[2]));
    }
    s.push_str("*ELEMENT, TYPE=C3D20, ELSET=BEAM\n");
    for (e, ns) in &elems {
        let first: Vec<String> = ns[..10].iter().map(|x| x.to_string()).collect();
        let rest: Vec<String> = ns[10..].iter().map(|x| x.to_string()).collect();
        s.push_str(&format!("{}, {},\n   {}\n", e, first.join(", "), rest.join(", ")));
    }
    s.push_str(&format!("*MATERIAL, NAME=AL\n*ELASTIC\n{}, {}\n*SOLID SECTION, ELSET=BEAM, MATERIAL=AL\n", CANT_E, CANT_NU));
    let write_set = |s: &mut String, name: &str, set: &[usize]| {
        s.push_str(&format!("*NSET, NSET={}\n", name));
        for chunk in set.chunks(8) {
            let parts: Vec<String> = chunk.iter().map(|x| x.to_string()).collect();
            s.push_str(&format!("{}\n", parts.join(", ")));
        }
    };
    write_set(&mut s, "FIXED", &fixed);
    write_set(&mut s, "TIP", &tip);
    s.push_str("*STEP\n*STATIC\n*BOUNDARY\nFIXED, 1, 3, 0.\n*CLOAD\n");
    for n in &tip {
        s.push_str(&format!("{}, 3, {:.6}\n", n, load_per));
    }
    s.push_str("*NODE FILE\nU, RF\n*EL FILE\nS\n*NODE PRINT, NSET=TIP\nU\n*END STEP\n");
    (s, nodes.len(), elems.len())
}

/// Parse tip z-displacements from a CalculiX .dat file (NODE PRINT block).
pub fn parse_dat_tip_delta(dat: &str) -> Option<f64> {
    let mut uz = Vec::new();
    let mut in_block = false;
    for line in dat.lines() {
        if line.contains("displacements") { in_block = true; continue; }
        if in_block {
            let parts: Vec<&str> = line.split_whitespace().collect();
            if parts.len() == 4 {
                if let Ok(v) = parts[3].parse::<f64>() { uz.push(v); }
            } else if !parts.is_empty() && parts[0].parse::<i64>().is_err() {
                in_block = false;
            }
        }
    }
    if uz.is_empty() { None } else { Some((uz.iter().sum::<f64>() / uz.len() as f64).abs()) }
}

// ---------------------------------------------------------------------------
// HTTP protocol types
// ---------------------------------------------------------------------------
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HealthResponse {
    pub status: String,
    pub version: String,
    /// Protocol version of the server; 0 when talking to a pre-0.1.2 server
    /// that does not report it.
    #[serde(default)]
    pub protocol: u32,
    pub ccx_available: bool,
    pub ccx_path: Option<String>,
    pub gmsh_available: bool,
    pub gmsh_path: Option<String>,
    pub threads: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct LoadCaseRequest {
    pub vehicle: VehicleParams,
    pub hardpoints: Hardpoints,
    pub case: LoadCase,
}

impl Default for LoadCaseRequest {
    fn default() -> Self {
        Self {
            vehicle: VehicleParams::default(),
            hardpoints: Hardpoints::default(),
            case: preset_cases().into_iter().next().unwrap(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct JobResponse {
    pub id: String,
    pub kind: String,
    /// queued | running | completed | failed | solver_missing
    pub status: String,
    pub message: String,
    pub result: Option<serde_json::Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CantileverResult {
    pub nodes: usize,
    pub elements: usize,
    pub dof_estimate: usize,
    pub theory_delta_mm: f64,
    pub fem_delta_mm: Option<f64>,
    pub error_pct: Option<f64>,
    pub solver: String,
}

// ---------------------------------------------------------------------------
// Tests: pinned to the Python prototype sample output
// ---------------------------------------------------------------------------
#[cfg(test)]
mod tests {
    use super::*;

    fn approx(actual: f64, expected: f64, rel: f64) {
        let tol = expected.abs() * rel + 1.0;
        assert!((actual - expected).abs() <= tol,
            "actual {actual:.2} vs expected {expected:.2} (tol {tol:.2})");
    }

    fn run(id: &str) -> LoadCaseResult {
        let case = preset_cases().into_iter().find(|c| c.id == id).unwrap();
        compute_load_case(&VehicleParams::default(), &Hardpoints::default(), &case).unwrap()
    }

    fn leg(r: &LoadCaseResult, name: &str) -> f64 {
        r.legs.iter().find(|l| l.name == name).unwrap().axial_n
    }

    #[test]
    fn lc1_cornering_matches_python() {
        let r = run("LC1");
        approx(r.contact_n[1], 1923.0, 0.01);
        approx(r.contact_n[2], 1202.0, 0.01);
        approx(leg(&r, "Pushrod"), -3037.0, 0.01);
        approx(leg(&r, "LCA_front"), 1272.0, 0.01);
        approx(r.lbj_on_upright_n[1], -3127.0, 0.01);
        approx(r.ubj_on_upright_n[1], 1387.0, 0.01);
        approx(r.mu_used, 1.60, 0.01);
        assert!(r.residual_force_n < 1e-6, "F residual {}", r.residual_force_n);
        assert!(r.residual_moment_nmm < 1e-6, "M residual {}", r.residual_moment_nmm);
    }

    #[test]
    fn lc2_braking_matches_python() {
        let r = run("LC2");
        approx(leg(&r, "LCA_front"), 3163.0, 0.01);
        approx(leg(&r, "UCA_front"), -1279.0, 0.01);
        approx(r.lbj_on_upright_n[0], 2254.0, 0.01);
        approx(r.brake_torque_nm, 319.0, 0.01);
        approx(r.caliper_force_n_at_90mm, 3543.0, 0.01);
        assert!(r.residual_moment_nmm < 1e-6);
    }

    #[test]
    fn lc3_bump_matches_python() {
        let r = run("LC3");
        approx(leg(&r, "Pushrod"), -4059.0, 0.01);
        approx(r.lbj_on_upright_n[2], -1977.0, 0.01);
        approx(r.contact_n[2], 2005.0, 0.01);
    }

    #[test]
    fn lc4_combined_matches_python() {
        let r = run("LC4");
        approx(leg(&r, "LCA_front"), 3672.0, 0.01);
        let lbj_mag = norm(r.lbj_on_upright_n);
        approx(lbj_mag, 3566.0, 0.01);
        approx(r.mu_used, 1.45, 0.01);
        assert!(!r.mu_exceeded);
    }

    #[test]
    fn lc5_kerb_matches_python() {
        let r = run("LC5");
        approx(leg(&r, "Pushrod"), -5158.0, 0.01);
        approx(r.lbj_on_upright_n[1], -3144.0, 0.01);
    }

    #[test]
    fn cantilever_theory() {
        approx(cantilever_theory_delta_mm(), 0.5714, 0.001);
        let (inp, nn, ne) = cantilever_inp(&CantileverParams::default());
        assert!(inp.contains("C3D20"));
        assert_eq!(ne, 20 * 4 * 4);
        assert!(nn > 500);
    }

    #[test]
    fn dat_parser() {
        let dat = " displacements (vx,vy,vz) for set TIP\n 1 0.0 0.0 -0.5\n 2 0.0 0.0 -0.6\n";
        let d = parse_dat_tip_delta(dat).unwrap();
        assert!((d - 0.55).abs() < 1e-9);
    }
}
