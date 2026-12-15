# Site imagery and elevation credits

The patches in this folder were baked by `tools/bake_sites.py`.

- **Aerial imagery (zoom 14–16, US sites):** U.S. Geological Survey, The National Map, USGS Imagery Only.
  Public domain.
- **Satellite imagery (zoom 9–12, and all levels at the transoceanic abort sites):**
  Sentinel-2 cloudless 2016 by EOX IT Services GmbH (https://s2maps.eu), licensed CC BY 4.0.
  Contains modified Copernicus Sentinel data 2016.
- **Elevation and bathymetry:** AWS Terrain Tiles (Terrarium encoding), from the Mapzen terrain dataset.
  Sources include SRTM and GMTED (USGS/NASA), ETOPO1 and GEBCO (NOAA, GEBCO), the USGS 3DEP/NED and others;
  see https://github.com/tilezen/joerd/blob/master/docs/attribution.md for the full list.

Pads and runways are flattened into the elevation at load time by the game.

## Roads, runways, aprons and buildings

`*_osm.txt`: map data © OpenStreetMap contributors, available under the Open Database License (ODbL 1.0),
https://www.openstreetmap.org/copyright. Extracted by `tools/bake_osm.py` (buildings with their tagged
heights or levels, highways, aeroway runways/taxiways/aprons, surface parking) and rendered by
`src/game/Surface.cpp` with procedural asphalt, concrete and runway markings. The extracted files are a
derivative database under the ODbL.
