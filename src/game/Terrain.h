// Photoreal site patches: baked aerial imagery draped on elevation grids, nested by detail level.
#pragma once
#include "../engine/GL.h"
#include "../sim/OrbCore.h"
#include <string>
#include <vector>

struct TerrainPatch
{
	std::string id;
	int zoom = 0;
	double latN = 0, latS = 0, lonW = 0, lonE = 0;
	Orb::V3 originEcef;      // patch centre (ECEF metres)
	Mesh mesh;
	Texture imagery;
	Texture water;           // deep-water mask from bathymetry (R8)
	double radius = 0;       // approx half-diagonal (m)
	bool loaded = false;
	std::vector<float> heights; int gw = 0, gh = 0; // for height queries
	MeshData pending;                  // built at load, uploaded once level overlaps are resolved
	std::vector<std::pair<double, double>> vertLatLon;
};

class Terrain
{
public:
	bool Load(const std::string& dir, int maxTexSize);
	/** Draw nested patches visible from the camera, coarse to fine. */
	std::vector<TerrainPatch>& Patches() { return patches_; }
	/** Ground height (m above sphere) at a lat/lon from the finest patch covering it, or 0. */
	double HeightAt(double lat, double lon) const;
private:
	std::vector<TerrainPatch> patches_;
};
