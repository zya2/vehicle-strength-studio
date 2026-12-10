#!/usr/bin/env bash
# Compute-server setup (Linux): CalculiX (MT build) + Gmsh, pinned versions.
# Target: Dell PowerEdge R320 / Xeon E5-2470 v2 / 32GB ECC, Ubuntu Server 24.04 or Debian 12.
# Run as root or with sudo. Idempotent-ish: re-running rebuilds into /opt.
set -euo pipefail

CCX_VER=2.24
GMSH_VER=4.13.1
PREFIX=/opt/vehicle-fea
mkdir -p "$PREFIX"/{bin,src} && cd "$PREFIX/src"

echo "== build dependencies"
apt-get update
DEBIAN_FRONTEND=noninteractive apt-get install -y \
  build-essential gfortran libblas-dev liblapack-dev \
  libglu1-mesa libx11-6 libxext6 libxft2 python3 curl tar bzip2

echo "== SPOOLES 2.2 + ARPACK (ccx dependencies)"
# SPOOLES MT build (multi-threaded solver)
if [ ! -d SPOOLES.2.2 ]; then
  curl -L -o spooles.tgz http://www.netlib.org/linalg/spooles/spooles.2.2.tgz
  mkdir SPOOLES.2.2 && tar xzf spooles.tgz -C SPOOLES.2.2
fi
# NOTE: SPOOLES needs small Makefile edits (CC, OPTLEVEL, MT lib target).
# The MT library target is `lib` with -D_POSIX_THREADS; see ccx INSTALL notes.
# Build both serial and MT libs:
( cd SPOOLES.2.2 && sed -i 's/CC = .*/CC = gcc/' Make.inc || true && make lib || true )
( cd SPOOLES.2.2/MT/src && make || true )

if [ ! -d ARPACK ]; then
  curl -L -o arpack.tar.gz https://github.com/opencollab/arpack-ng/archive/refs/tags/3.9.1.tar.gz
  tar xzf arpack.tar.gz && mv arpack-ng-3.9.1 ARPACK
  ( cd ARPACK && ./bootstrap && ./configure && make -j"$(nproc)" )
fi

echo "== CalculiX ccx $CCX_VER (MT)"
if [ ! -d "CalculiX/ccx_$CCX_VER" ]; then
  curl -O "http://www.dhondt.de/ccx_${CCX_VER}.src.tar.bz2"
  tar --no-same-owner -xjf "ccx_${CCX_VER}.src.tar.bz2"
fi
cd "CalculiX/ccx_$CCX_VER/src"
# Makefile_MT expects SPOOLES/ARPACK paths; adjust to our tree
sed -i "s|SPOOLES.*|SPOOLES = $PREFIX/src/SPOOLES.2.2|" Makefile_MT || true
make -f Makefile_MT -j"$(nproc)" || make -f Makefile_MT
cp "ccx_${CCX_VER}_MT" "$PREFIX/bin/ccx" 2>/dev/null || cp ccx_* "$PREFIX/bin/ccx"
cd "$PREFIX/src"

echo "== Gmsh $GMSH_VER"
if [ ! -x "$PREFIX/bin/gmsh" ]; then
  curl -L -o gmsh.tgz "https://gmsh.info/bin/Linux/gmsh-${GMSH_VER}-Linux64.tgz"
  tar xzf gmsh.tgz
  cp "gmsh-${GMSH_VER}-Linux64/bin/gmsh" "$PREFIX/bin/gmsh"
fi

echo "== versions"
"$PREFIX/bin/ccx" 2>&1 | head -3 || true
"$PREFIX/bin/gmsh" --version

echo "== validation + benchmark (cantilever, theory check included)"
python3 "$(dirname "$0")/bench_ccx.py" --ccx "$PREFIX/bin/ccx" --threads 1,4,6,8,10

echo "Done. Record the fastest thread count in the server config."
echo "Optional next step: rebuild ccx with PARDISO (Intel oneAPI MKL) for"
echo "large models -- SPOOLES struggles beyond ~1M DOF."
