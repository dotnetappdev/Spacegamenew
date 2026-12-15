# Vehicle models

| File | Source |
| --- | --- |
| `orbiter.glb`, `external_tank.glb`, `srb.glb` | NASA 3D Resources: "Space Shuttle (D)" (with payload bay doors, SSME and OMS engines) and "Space Shuttle Parts". Converted to game axes and metres by `tools/blender/build_shuttle.py`. |
| `iss.glb` | NASA 3D Resources: "International Space Station (ISS) (D) (IGOAL)", reduced from 2.7 M to 0.2 M triangles, textures scaled down, mirrored back to the real station's handedness (`tools/blender/build_iss.py`). |
| `falcon_*.glb`, `dragon.glb` | Built for this project by `tools/blender/build_falcon.py` (generic "Falcon-class" and "Dragon-class" vehicles from public dimensions, no logos). |

NASA 3D Resources (https://github.com/nasa/NASA-3D-Resources) are released by NASA "free and without copyright".
NASA insignia shown on the historical orbiter model do not imply endorsement by NASA of this project
(see https://www.nasa.gov/nasa-brand-center/images-and-media).

Rebuild everything with `tools/fetch_nasa_models.sh` (needs git, Node.js and Blender's `bpy` module).
