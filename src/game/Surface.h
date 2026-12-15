// OpenStreetMap surface detail around the high-resolution sites: roads, runways, taxiways, aprons
// and extruded buildings, draped on the terrain heights at load time.
#pragma once
#include "../engine/GL.h"
#include "../sim/OrbCore.h"
#include <string>
#include <vector>

class Terrain;

struct SurfaceSite
{
	std::string id;
	Orb::V3 originEcef;
	double radius = 0;
	Mesh mesh;
	int buildings = 0, lines = 0, areas = 0;
};

class Surface
{
public:
	/** Reads assets/sites/<patch>_osm.txt for every site patch that has one. */
	void Load(const std::string& dir, const Terrain& terrain);
	std::vector<SurfaceSite>& Sites() { return sites_; }
private:
	std::vector<SurfaceSite> sites_;
};
