#!/bin/sh
# Builds the Pawn VM from the bundled source rpm, compiles the module with the
# repo CI flags and runs the simulated-MSR tests. Needs gcc, python3, pip.
set -e
REPO=${1:-.}            # PawnIO.Modules checkout
W=$(mktemp -d); cd "$W"
pip install rpmfile zstandard --break-system-packages -q
python3 - "$REPO" <<'PY'
import rpmfile, os, sys
repo=sys.argv[1]
for f,d in (("pawn-4.1.7152-1.el9.x86_64.rpm","bin"),("pawn-4.1.7152-1.el9.src.rpm","src")):
    os.makedirs(d,exist_ok=True)
    with rpmfile.open(os.path.join(repo,"_pawn",f)) as r:
        for m in r.getmembers():
            if m.isdir: continue
            p=os.path.join(d,m.name.lstrip("./")); os.makedirs(os.path.dirname(p),exist_ok=True)
            try: open(p,"wb").write(r.extractfile(m).read()); os.chmod(p,0o755)
            except Exception: pass
PY
unzip -q src/pawn-4.1.7152.zip -d src
A=$W/src/amx
bin/usr/bin/pawncc "$REPO/IntelBidirProchot.p" -i"$REPO/include" -C64 -\;+ -\(+ -p -o"$W/m.amx"
gcc -O1 -w -DPAWN_CELL_SIZE=64 -DLINUX -DAMX_NODYNALOAD -DHAVE_STDINT_H -I$A -I$W/src/linux \
  "$(dirname "$0")/sim_test.c" $A/amx.c $A/amxaux.c $A/amxcore.c -o sim_test
./sim_test "$W/m.amx"
