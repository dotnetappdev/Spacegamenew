#!/usr/bin/env bash
# Rebuilds assets/models/*.glb from source. Needs git, Node.js (npm) and Blender's Python module
# (pip install bpy) or Blender itself (blender -b -P <script> -- args).
# NASA 3D Resources: https://github.com/nasa/NASA-3D-Resources (released without copyright).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WORK="${WORK:-$ROOT/build/model_src}"
PY="${BLENDER_PY:-python3}"
mkdir -p "$WORK/raw"
cd "$WORK"
if [ ! -d nasa3d ]; then
  git clone --filter=blob:none --no-checkout --depth 1 https://github.com/nasa/NASA-3D-Resources nasa3d
fi
cd nasa3d
git checkout HEAD -- "3D Models/Space Shuttle (D)" "3D Models/Space Shuttle Parts/External tank.glb" \
  "3D Models/Space Shuttle Parts/Solid Rocket Booster.glb" \
  "3D Models/International Space Station (ISS) (D) (IGOAL)/International Space Station (ISS).glb"
cd "$WORK"
[ -d node_modules/@gltf-transform ] || npm i --no-save @gltf-transform/core @gltf-transform/extensions draco3dgltf
cp "$ROOT/tools/blender/undraco.mjs" .
M="nasa3d/3D Models"
node undraco.mjs "$M/Space Shuttle (D)/Space Shuttle (D).glb" raw/Space_Shuttle__D_.glb
node undraco.mjs "$M/Space Shuttle (D)/Space Shuttle (D) eng.glb" raw/shuttleD_eng.glb
node undraco.mjs "$M/Space Shuttle (D)/Space Shuttle (D) rcs.glb" raw/shuttleD_rcs.glb
node undraco.mjs "$M/Space Shuttle Parts/External tank.glb" raw/External_tank.glb
node undraco.mjs "$M/Space Shuttle Parts/Solid Rocket Booster.glb" raw/Solid_Rocket_Booster.glb
node undraco.mjs "$M/International Space Station (ISS) (D) (IGOAL)/International Space Station (ISS).glb" raw/International_Space_Station__ISS_.glb
# the payload-bay door models reference two missing textures: give them a plain panel texture
mkdir -p doors
for s in prt stb; do cp "$M/Space Shuttle (D)/Space Shuttle (D) door-$s.glb" doors/$s.glb; done
"$PY" - <<'PY'
from PIL import Image, ImageDraw
im = Image.new('RGB', (512, 512), (222, 221, 214)); d = ImageDraw.Draw(im)
for i in range(0, 512, 64): d.line([(i, 0), (i, 512)], fill=(170, 170, 165), width=2)
im.save('doors/SHUT-DOO.JPG'); im.save('doors/SHUT-DOA.JPG')
PY
node undraco.mjs doors/prt.glb raw/shuttleD_door_prt.glb
node undraco.mjs doors/stb.glb raw/shuttleD_door_stb.glb
"$PY" "$ROOT/tools/blender/build_shuttle.py" -- raw "$ROOT/assets/models"
"$PY" "$ROOT/tools/blender/build_iss.py" -- raw/International_Space_Station__ISS_.glb "$ROOT/assets/models" - 200000
"$PY" "$ROOT/tools/blender/build_falcon.py" -- "$ROOT/assets/models"
rm -rf "$ROOT/assets/models/.tmp_images"
echo "models written to $ROOT/assets/models"
