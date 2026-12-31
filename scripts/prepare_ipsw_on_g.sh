#!/bin/bash
set -euo pipefail
ROOT="/mnt/g/rmx2001-ios26"
REPO="$ROOT/rmx2001-ios26"
IPSW="$ROOT/ipsw/iPhone12,3_26.5.2_23F84_Restore.ipsw"
EXPECTED_SHA="49714db41d2e590e7b1fda55c090a53af5fc9d3293352449e879a664f8c0602b"

echo "=== 1. Verify IPSW SHA-256 ==="
ls -lh "$IPSW"
ACTUAL_SHA=$(sha256sum "$IPSW" | awk '{print $1}')
echo "ACTUAL_SHA=$ACTUAL_SHA"
test "$ACTUAL_SHA" = "$EXPECTED_SHA"
echo "IPSW SHA-256 VERIFIED!"

echo "=== 2. Compile de_pac_fast.so ==="
mkdir -p "$ROOT/work"
gcc -O3 -shared -fPIC "$REPO/tools/de_pac_fast.c" -o "$REPO/tools/libde_pac_fast.so"
ls -lh "$REPO/tools/libde_pac_fast.so"

echo "=== 3. Inspect IPSW contents (DMGs / BuildManifest) ==="
python3 - "$IPSW" <<'PY'
import sys, zipfile
with zipfile.ZipFile(sys.argv[1]) as z:
    for info in sorted(z.infolist(), key=lambda x: -x.file_size)[:20]:
        print(f"{info.file_size/1024/1024:8.1f} MiB  {info.filename}")
PY

echo "READY: IPSW verified and de_pac_fast built on G:/rmx2001-ios26."
