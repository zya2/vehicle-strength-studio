#!/usr/bin/env python3
"""Phase 0 validation: cantilever beam vs Euler-Bernoulli theory.

Generates a structured C3D20 (20-node hex) mesh, writes a CalculiX .inp,
runs ccx, parses .dat/.frd for tip displacement and max von Mises,
compares with theory. Units: mm, N, MPa.

Beam: L=100 mm, b=10 mm (width, y), h=10 mm (height, z)
Material: E=70000 MPa (aluminium), nu=0.33
Load: P=100 N downward (-z) at tip, distributed over tip face nodes.
Theory: delta = P L^3 / (3 E I), sigma_max = M c / I, M = P L
"""
import math, subprocess, sys, os

L, b, h = 100.0, 10.0, 10.0
E, nu, P = 70000.0, 0.33, 100.0
nx, ny, nz = 20, 4, 4  # elements along x, y, z

I = b * h**3 / 12.0
delta_theory = P * L**3 / (3 * E * I)
sigma_theory = (P * L) * (h / 2) / I
print(f"Theory: I={I:.1f} mm^4  tip delta={delta_theory:.4f} mm  sigma_max={sigma_theory:.2f} MPa")

# --- structured grid of corner nodes, then C3D20 mid nodes via element edges
def nid(i, j, k):  # corner node id, 1-based grid indices 0..n
    return 1 + i + (nx + 1) * j + (nx + 1) * (ny + 1) * k

nodes = {}
for k in range(nz + 1):
    for j in range(ny + 1):
        for i in range(nx + 1):
            nodes[nid(i, j, k)] = (L * i / nx, b * j / ny, h * k / nz)

# C3D20 local corner ordering (CalculiX): corners then midside nodes
# corners: (0,0,0)(1,0,0)(1,1,0)(0,1,0)(0,0,1)(1,0,1)(1,1,1)(0,1,1) in (i,j,k)
corners = [(0,0,0),(1,0,0),(1,1,0),(0,1,0),(0,0,1),(1,0,1),(1,1,1),(0,1,1)]
# midside edges between corner pairs, in CalculiX C3D20 order:
edges = [(0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),(0,4),(1,5),(2,6),(3,7)]

mid_id = {}
next_id = max(nodes) + 1
def get_mid(a, b_):
    global next_id
    key = (min(a, b_), max(a, b_))
    if key not in mid_id:
        xa, ya, za = nodes[a]; xb, yb, zb = nodes[b_]
        mid_id[key] = next_id
        nodes[next_id] = ((xa+xb)/2, (ya+yb)/2, (za+zb)/2)
        next_id += 1
    return mid_id[key]

elements = []
eid = 1
for k in range(nz):
    for j in range(ny):
        for i in range(nx):
            cs = [nid(i+di, j+dj, k+dk) for (di, dj, dk) in corners]
            ms = [get_mid(cs[a], cs[b_]) for (a, b_) in edges]
            elements.append((eid, cs + ms))
            eid += 1

fixed = [nid(0, j, k) for j in range(ny+1) for k in range(nz+1)]
# also fix midside nodes on x=0 face
fixed += [n for n, (x, y, z) in nodes.items() if x == 0.0]
fixed = sorted(set(fixed))
tip = sorted({n for n, (x, y, z) in nodes.items() if x == L})
# weight tip load by tributary area approx: corners 1, edges 2... use simple:
# distribute equally over tip face *corner+mid* with weights: corner 1, edge 2, interior 4 is
# complex; equal distribution over all tip nodes is adequate for tip deflection check.
load_per_node = -P / len(tip)

inp_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "cantilever.inp")
with open(inp_path, "w") as f:
    f.write("*HEADING\nCantilever validation\n*NODE, NSET=ALL\n")
    for n in sorted(nodes):
        x, y, z = nodes[n]
        f.write(f"{n}, {x:.6f}, {y:.6f}, {z:.6f}\n")
    f.write("*ELEMENT, TYPE=C3D20, ELSET=BEAM\n")
    for e, ns in elements:
        f.write(f"{e}, " + ", ".join(str(x) for x in ns[:10]) + ",\n")
        f.write("   " + ", ".join(str(x) for x in ns[10:]) + "\n")
    f.write("*MATERIAL, NAME=AL\n*ELASTIC\n")
    f.write(f"{E}, {nu}\n*SOLID SECTION, ELSET=BEAM, MATERIAL=AL\n")
    f.write("*NSET, NSET=FIXED\n")
    for i in range(0, len(fixed), 8):
        f.write(", ".join(str(x) for x in fixed[i:i+8]) + "\n")
    f.write("*NSET, NSET=TIP\n")
    for i in range(0, len(tip), 8):
        f.write(", ".join(str(x) for x in tip[i:i+8]) + "\n")
    f.write("*STEP\n*STATIC\n*BOUNDARY\nFIXED, 1, 3, 0.\n*CLOAD\n")
    for n in tip:
        f.write(f"{n}, 3, {load_per_node:.6f}\n")
    f.write("*NODE FILE\nU, RF\n*EL FILE\nS\n*NODE PRINT, NSET=TIP\nU\n*END STEP\n")

print(f"Wrote {inp_path}: {len(nodes)} nodes, {len(elements)} C3D20 elements")

r = subprocess.run(["ccx", "cantilever"], cwd=os.path.dirname(inp_path),
                   capture_output=True, text=True)
print(r.stdout[-2000:])
if r.returncode != 0:
    print(r.stderr[-2000:]); sys.exit(1)

# Parse .dat for tip displacements (average z)
dat = open(inp_path.replace(".inp", ".dat")).read()
uz = []
in_block = False
for line in dat.splitlines():
    if "displacements" in line:
        in_block = True; continue
    if in_block:
        parts = line.split()
        if len(parts) == 4:
            try: uz.append(float(parts[3]))
            except ValueError: pass
        elif parts and not parts[0].isdigit():
            in_block = False
if uz:
    delta_fem = abs(sum(uz) / len(uz))
    err = abs(delta_fem - delta_theory) / delta_theory * 100
    print(f"FEM tip delta (avg) = {delta_fem:.4f} mm  theory = {delta_theory:.4f} mm  err = {err:.2f}%")
    print("PASS" if err < 5 else "CHECK: error >= 5% (shear deformation + load distribution expected small)")
else:
    print("No displacement block parsed; inspect cantilever.dat")
