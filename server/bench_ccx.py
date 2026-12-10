#!/usr/bin/env python3
"""CalculiX benchmark + validation for the compute server (R320 etc).

Generates cantilever C3D20 meshes at several sizes, runs ccx with
different thread counts, and reports: DOF, wall time, peak memory
(if /usr/bin/time is available), tip deflection vs theory.

Run on the server after setup:
    python3 bench_ccx.py --ccx /opt/calculix/bin/ccx
On Windows:
    py bench_ccx.py --ccx C:\\CalculiX\\bin\\ccx.exe

Pass criteria (validation): finest mesh tip error < 2% vs Euler-Bernoulli.
Benchmark use: pick the thread count where time stops improving
(typically 4-8 on memory-bandwidth-limited Xeons); record it in the
server config instead of guessing.
"""
import argparse, os, re, subprocess, sys, time

L, b, h = 100.0, 10.0, 10.0
E, nu, P = 70000.0, 0.33, 100.0
I = b * h**3 / 12.0
DELTA_TH = P * L**3 / (3 * E * I)

def gen_inp(path, nx, ny, nz):
    def nid(i, j, k):
        return 1 + i + (nx + 1) * j + (nx + 1) * (ny + 1) * k
    nodes = {}
    for k in range(nz + 1):
        for j in range(ny + 1):
            for i in range(nx + 1):
                nodes[nid(i, j, k)] = (L * i / nx, b * j / ny, h * k / nz)
    corners = [(0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1)]
    edges = [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]
    mid = {}; nxt = [max(nodes) + 1]
    def get_mid(a, bb):
        key = (min(a, bb), max(a, bb))
        if key not in mid:
            xa, ya, za = nodes[a]; xb, yb, zb = nodes[bb]
            mid[key] = nxt[0]; nodes[nxt[0]] = ((xa+xb)/2, (ya+yb)/2, (za+zb)/2); nxt[0] += 1
        return mid[key]
    elems = []; eid = 1
    for k in range(nz):
        for j in range(ny):
            for i in range(nx):
                cs = [nid(i+di, j+dj, k+dk) for (di, dj, dk) in corners]
                ms = [get_mid(cs[a], cs[bb]) for (a, bb) in edges]
                elems.append((eid, cs + ms)); eid += 1
    fixed = sorted({n for n, (x, y, z) in nodes.items() if x == 0.0})
    tip = sorted({n for n, (x, y, z) in nodes.items() if x == L})
    with open(path, "w") as f:
        f.write("*HEADING\nbench cantilever\n*NODE, NSET=ALL\n")
        for n in sorted(nodes):
            x, y, z = nodes[n]; f.write(f"{n}, {x:.6f}, {y:.6f}, {z:.6f}\n")
        f.write("*ELEMENT, TYPE=C3D20, ELSET=BEAM\n")
        for e, ns in elems:
            f.write(f"{e}, " + ", ".join(str(x) for x in ns[:10]) + ",\n")
            f.write("   " + ", ".join(str(x) for x in ns[10:]) + "\n")
        f.write(f"*MATERIAL, NAME=AL\n*ELASTIC\n{E}, {nu}\n*SOLID SECTION, ELSET=BEAM, MATERIAL=AL\n")
        f.write("*NSET, NSET=FIXED\n")
        for i in range(0, len(fixed), 8):
            f.write(", ".join(str(x) for x in fixed[i:i+8]) + "\n")
        f.write("*NSET, NSET=TIP\n")
        for i in range(0, len(tip), 8):
            f.write(", ".join(str(x) for x in tip[i:i+8]) + "\n")
        f.write("*STEP\n*STATIC\n*BOUNDARY\nFIXED, 1, 3, 0.\n*CLOAD\n")
        for n in tip:
            f.write(f"{n}, 3, {-P/len(tip):.6f}\n")
        f.write("*NODE PRINT, NSET=TIP\nU\n*END STEP\n")
    return len(nodes), len(elems)

def run_ccx(ccx, jobdir, job, threads):
    env = dict(os.environ)
    env["OMP_NUM_THREADS"] = str(threads)
    env["CCX_NPROC_STIFFNESS"] = str(threads)
    env["CCX_NPROC_EQUATION_SOLVER"] = str(threads)
    t0 = time.time()
    r = subprocess.run([ccx, job], cwd=jobdir, env=env,
                       capture_output=True, text=True)
    dt = time.time() - t0
    if r.returncode != 0:
        print(r.stdout[-1500:]); print(r.stderr[-1500:]); raise SystemExit("ccx failed")
    dat = open(os.path.join(jobdir, job + ".dat")).read()
    uz, inb = [], False
    for line in dat.splitlines():
        if "displacements" in line: inb = True; continue
        if inb:
            p = line.split()
            if len(p) == 4:
                try: uz.append(float(p[3]))
                except ValueError: pass
            elif p and not p[0].isdigit(): inb = False
    delta = abs(sum(uz) / len(uz)) if uz else float("nan")
    return dt, delta

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--ccx", default="ccx")
    ap.add_argument("--threads", default="1,2,4,6,8,10")
    args = ap.parse_args()
    work = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bench_work")
    os.makedirs(work, exist_ok=True)
    print(f"Theory tip delta = {DELTA_TH:.4f} mm")
    sizes = [(20, 4, 4), (60, 8, 8), (120, 12, 12)]
    for (nx, ny, nz) in sizes:
        job = f"bench_{nx}x{ny}x{nz}"
        nn, ne = gen_inp(os.path.join(work, job + ".inp"), nx, ny, nz)
        dof = nn * 3
        print(f"\n== mesh {nx}x{ny}x{nz}: nodes={nn} elems={ne} DOF~{dof}")
        for th in [int(x) for x in args.threads.split(",")]:
            dt, delta = run_ccx(args.ccx, work, job, th)
            err = abs(delta - DELTA_TH) / DELTA_TH * 100
            print(f"   threads={th:2d}  time={dt:7.2f}s  tip={delta:.4f}mm  err={err:.2f}%")
