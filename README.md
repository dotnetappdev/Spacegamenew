# Orbital Ops

A spaceflight game built on its own C++ engine (OpenGL 4.1). You fly reusable Falcon-class boosters and the Space Shuttle
from the real launch pads and land on the real landing zones, drone ships and runways. The Earth is
photoreal and modelled at true scale.

![Falcon-class ascent through max-Q](docs/images/falcon_ascent.jpg)

| | |
|---|---|
| ![Booster landing at LZ-1](docs/images/booster_landing_lz1.jpg) | ![Shuttle ascent](docs/images/shuttle_ascent.jpg) |
| ![LC-39A from 2.5 km](docs/images/cape_lc39a.jpg) | ![Orbiter rollout at the KSC Shuttle Landing Facility](docs/images/shuttle_rollout_ksc.jpg) |
| ![Shuttle ascent with the NASA orbiter model](docs/images/shuttle_ascent_nasa_model.jpg) | ![Orbiter docked at the ISS](docs/images/shuttle_docked_iss.jpg) |
| ![Falcon Heavy-class on the pad](docs/images/falcon_heavy_pad.jpg) | ![Falcon Heavy-class ascent](docs/images/falcon_heavy_ascent.jpg) |
| ![Crew capsule docked at IDA-2](docs/images/iss_dragon_docked.jpg) | ![LC-39A roads and buildings](docs/images/ksc_lc39a_roads_buildings.jpg) |
| ![The VAB from the air](docs/images/ksc_vab_aerial.jpg) | ![LZ-1 and the Cape industrial area](docs/images/booster_landing_lz1_buildings.jpg) |

### Vehicle models

| | | |
|---|---|---|
| ![Shuttle stack](docs/images/model_shuttle_stack.jpg) | ![Falcon 9-class with crew capsule](docs/images/model_falcon9_dragon.jpg) | ![Falcon Heavy-class](docs/images/model_falcon_heavy.jpg) |
| ![Orbiter](docs/images/model_orbiter.jpg) | ![ISS](docs/images/model_iss.jpg) | ![Crew capsule](docs/images/model_dragon.jpg) |

## What's in it

**Falcon-class missions**
- Launch sites: LC-39A, SLC-40 (Cape Canaveral) and SLC-4E (Vandenberg).
- Payloads:
  - Starlink batches, deployed as a spreading train of satellites.
  - ISS cargo capsules, which phase, rendezvous and dock with the station.
- Booster recovery, from boostback through entry burn and grid-fin steering to landing burn:
  - Landing zones LZ-1, LZ-2 and LZ-4.
  - Drone ships in the Atlantic and Pacific.
- Webcast-style telemetry:
  - Stage 1 and Stage 2 speed and altitude gauges, and propellant bars.
  - T+ clock and milestone timeline.

**Space Shuttle missions**
- Ascent: SRB thrust profile, throttle bucket, 3 g limit, SRB and ET separation, OMS-2.
- ISS rendezvous: phasing, Hohmann transfer, R-bar approach and docking.
- Return:
  - Deorbit burn, then entry guided by drag and bank control.
  - TAEM heading alignment, then the 19° outer glideslope, pre-flare and flare.
  - Touchdown, drag chute and rollout.
- Landing sites:
  - Kennedy SLF (runways 15 and 33), Edwards 22 and White Sands 17.
  - Transoceanic abort sites: Zaragoza, Morón, Istres and Ben Guerir.

**World**
- Earth:
  - 8K day map with night lights, normal map, ocean specular, cloud layer and cloud shadows.
  - Real-time Rayleigh and Mie atmosphere, including aerial perspective.
- Photoreal sites (Cape Canaveral, Vandenberg, Edwards, White Sands and the abort sites):
  - Aerial and satellite imagery draped on real elevation data, in nested detail levels from 550 km down to about 2 m per pixel.
  - Pads and runways are flattened into the terrain.
- Real-time sky: the Sun, Moon and Milky Way are placed for the actual date and time, so launches can happen at day, dusk or night.
- About 5,900 Starlink satellites in their real orbital shells (53°, 53.2°, 70°, 97.6° and 43°).
- The ISS on its real 51.6° orbit, with solar arrays that track the Sun.
- Roads, runways, taxiways, aprons and about 2,100 buildings from OpenStreetMap around the Cape, KSC, Vandenberg and Edwards.
  Runway markings (piano keys, touchdown zones, centrelines), road lines and lit windows at night are drawn procedurally.

**Vehicles**
- Orbiter, external tank, SRBs and ISS come from NASA's public 3D models, cleaned up and re-textured in Blender
  (payload bay doors open on orbit, docking system, landing gear).
- Falcon 9-class, Falcon Heavy-class and the crew/cargo capsule are original Blender models with no logos:
  animated grid fins and landing legs, side boosters with nose cones, fairing halves, capsule nose cone.
- Several craft can dock with the ISS at the forward port (IDA-2).

**Engine**
- Precision: true-scale ECEF world, rendered camera-relative in double precision.
- Logarithmic depth from 10 cm out to the Moon.
- HDR pipeline with bloom and ACES tonemapping.
- PBR (GGX) vehicles with sun shadows cast onto the pads and terrain, procedural exhaust plumes with shock diamonds, and smoke and steam particles.
- Headless flight tests (`simtest`) cover every launch and landing combination.

## Building

You need CMake 3.16+ and a C++17 compiler. GLFW is taken from the system if it's there; otherwise CMake downloads it.
Everything else (glad, Dear ImGui, stb) is in `third_party/`.

**Windows (Visual Studio 2022)**
```
cmake -S . -B build
cmake --build build --config Release
build\Release\OrbitalOps.exe
```

**macOS**
```
brew install cmake glfw
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/OrbitalOps
```

**Linux (Debian/Ubuntu)**
```
sudo apt install build-essential cmake libglfw3-dev
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/OrbitalOps
```

The game finds `assets/` and `shaders/` on its own when you run it from the build folder or the repository root.

## Controls

| Key | Action |
|---|---|
| Mouse drag / wheel | Orbit the camera / zoom |
| V | Camera: chase, ground tracking (long lens), orbital, free (I J K ; R F to fly) |
| Tab | Next vehicle (stack, booster, second stage, orbiter, ISS…) |
| , / . | Time warp down / up (limited automatically while something is flying in the atmosphere) |
| Space | Pause |
| M | Toggle manual control of the focused vehicle |
| W / S, arrows, B | Manual: throttle, steer (pitch/yaw, or bank and pitch for the orbiter), speedbrake |
| D | Deorbit menu: choose any runway, including the abort sites |
| U | Undock from the ISS |
| O / L / T / C | Orbits / Starlink / trails / clouds |
| [ / ] | Exposure |
| H / F1 | Hide HUD / help |
| F12 | Screenshot |
| Esc | Mission menu |

Headless screenshots, used for testing:
`OrbitalOps --screenshot out.png --mission falcon --met 70 --yaw 2.5 --pitch 0.3 --dist 300 --utc-hour 15`
(see `src/main.cpp` for all options).

## Flight tests

```
./build/simtest falcon    # 5 missions: RTLS and drone ship landings from both coasts, ISS cargo
./build/simtest shuttle   # 5 missions: ISS docking then KSC, Edwards, White Sands, a TAL site
```

## Rebuilding the site imagery

`tools/bake_sites.py` downloads and bakes the imagery and elevation patches listed in it into `assets/sites/`.
It needs Python 3 with Pillow and NumPy. Set `TILE_CACHE=/some/dir` to keep a download cache.

## Rebuilding the models and map data

- `tools/fetch_nasa_models.sh` fetches the NASA source models; the `tools/blender/build_*.py` scripts turn them
  (and the procedural Falcon-class and capsule models) into `assets/models/*.glb`. They need the `bpy` pip wheel
  (Blender as a Python module) and, for Draco-compressed sources, Node with `tools/blender/undraco.mjs`.
- `tools/blender/gallery.py` renders the studio shots above.
- `tools/bake_osm.py --extra` downloads OpenStreetMap features into `assets/sites/*_osm.txt`.

## Credits

See `assets/textures/CREDITS.md`, `assets/sites/CREDITS.md`, `assets/models/CREDITS.md` and `assets/fonts/OFL.txt`.
Map data © OpenStreetMap contributors (ODbL). This is a fan project with no affiliation to NASA or any launch provider.
