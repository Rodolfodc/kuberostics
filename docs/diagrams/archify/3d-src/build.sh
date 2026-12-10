#!/usr/bin/env bash
# Rebuild architecture-3d.html. Needs a node_modules dir with three (v0.180.0) and esbuild; pass it as $1.
set -euo pipefail
NM="${1:?path to node_modules containing three and esbuild}"
cd "$(dirname "$0")"
NODE_PATH="$NM" "$NM/.bin/esbuild" main.js --bundle --minify --format=iife --outfile=bundle.tmp.js --log-level=warning
python3 - <<'PY'
t=open('template.html').read(); b=open('bundle.tmp.js').read().replace('</script','<\\/script')
open('../architecture-3d.html','w').write(t.replace('/*BUNDLE*/',b))
PY
rm bundle.tmp.js
