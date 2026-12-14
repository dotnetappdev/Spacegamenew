#include "Terrain.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <sstream>

using namespace Orb;

// minimal JSON field extraction for sites.json (flat objects of numbers/strings)
static std::vector<std::string> SplitObjects(const std::string& s)
{
	std::vector<std::string> out;
	size_t p = s.find('[');
	while (true)
	{
		const size_t a = s.find('{', p);
		if (a == std::string::npos) break;
		const size_t b = s.find('}', a);
		out.push_back(s.substr(a, b - a + 1));
		p = b + 1;
	}
	return out;
}
static std::string Field(const std::string& o, const std::string& key)
{
	const size_t k = o.find("\"" + key + "\"");
	if (k == std::string::npos) return {};
	size_t c = o.find(':', k) + 1;
	while (c < o.size() && (o[c] == ' ' || o[c] == '"')) ++c;
	size_t e = c;
	while (e < o.size() && o[e] != ',' && o[e] != '"' && o[e] != '}' && o[e] != '\n') ++e;
	return o.substr(c, e - c);
}

static double TileYToLat(double y, int z)
{
	const double n = std::pow(2.0, z);
	return std::atan(std::sinh(kPi * (1 - 2 * y / n))) / kDeg;
}

bool Terrain::Load(const std::string& dir, int maxTexSize)
{
	const std::string json = ReadTextFile(dir + "/sites.json");
	if (json.empty()) return false;
	// sites whose ground must be flat (pads, landing zones, runways)
	struct Flat { double lat, lon, elev, radius, heading, length, width; };
	std::vector<Flat> flats;
	for (const Site& s : LaunchSites()) flats.push_back({s.lat, s.lon, s.elev, 120, 0, 0, 0});
	for (const Site& s : BoosterLandingSites()) if (s.type == Site::LandingPad) flats.push_back({s.lat, s.lon, s.elev, 80, 0, 0, 0});
	for (const Site& s : Runways()) flats.push_back({s.lat, s.lon, s.elev, 0, s.heading, s.length + 1200, s.width + 80});

	for (const std::string& o : SplitObjects(json))
	{
		TerrainPatch p;
		p.id = Field(o, "id");
		p.zoom = std::stoi(Field(o, "zoom"));
		const int x0 = std::stoi(Field(o, "x0")), y0 = std::stoi(Field(o, "y0")), n = std::stoi(Field(o, "tiles"));
		p.lonW = std::stod(Field(o, "lonW")); p.lonE = std::stod(Field(o, "lonE"));
		p.latN = std::stod(Field(o, "latN")); p.latS = std::stod(Field(o, "latS"));
		const double demScale = std::stod(Field(o, "demScale")), demOffset = std::stod(Field(o, "demOffset"));
		Texture demTex;
		std::vector<unsigned short> dem;
		if (!demTex.Load16(dir + "/" + Field(o, "dem"), dem)) { std::fprintf(stderr, "missing dem for %s\n", p.id.c_str()); continue; }
		const int dw = demTex.w, dh = demTex.h;
		if (!p.imagery.LoadFile(dir + "/" + Field(o, "image"), true, true, true, maxTexSize)) continue;

		const double latC = TileYToLat(y0 + n / 2.0, p.zoom);
		const double lonC = (p.lonW + p.lonE) / 2;
		p.originEcef = LatLonToEcef(latC, lonC, 0);
		const int G = 128;
		p.gw = p.gh = G + 1;
		p.heights.resize((size_t)p.gw * p.gh);
		MeshData md;
		std::vector<V3> pos((size_t)(G + 1) * (G + 1));
		for (int j = 0; j <= G; ++j)
			for (int i = 0; i <= G; ++i)
			{
				const double fu = (double)i / G, fv = (double)j / G;
				const double lon = p.lonW + (p.lonE - p.lonW) * fu;
				const double lat = TileYToLat(y0 + n * fv, p.zoom);
				// bilinear DEM sample
				const double dx = fu * (dw - 1), dy = fv * (dh - 1);
				const int ix = std::min((int)dx, dw - 2), iy = std::min((int)dy, dh - 2);
				const double tx = dx - ix, ty = dy - iy;
				auto H = [&](int a, int b) { return dem[(size_t)b * dw + a] * demScale + demOffset; };
				double h = H(ix, iy) * (1 - tx) * (1 - ty) + H(ix + 1, iy) * tx * (1 - ty) + H(ix, iy + 1) * (1 - tx) * ty + H(ix + 1, iy + 1) * tx * ty;
				h = std::max(h, 0.0);
				// flatten pads and runways (and blend into the surroundings)
				const V3 here = LatLonToEcef(lat, lon, 0);
				for (const Flat& f : flats)
				{
					const V3 c = LatLonToEcef(f.lat, f.lon, 0);
					double d;
					double r;
					if (f.length > 0)
					{
						const Enu e = LocalFrame(c);
						const double a = f.heading * kDeg;
						const V3 along = e.north * std::cos(a) + e.east * std::sin(a);
						const V3 rel = here - c;
						const double u = std::fabs(Dot(rel, along)) - f.length / 2, v = std::fabs(Dot(rel, Cross(e.up, along))) - f.width / 2;
						d = std::sqrt(std::max(u, 0.0) * std::max(u, 0.0) + std::max(v, 0.0) * std::max(v, 0.0));
						r = 0;
					}
					else { d = (here - c).Len(); r = f.radius; }
					const double blend = 400.0;
					if (d < r + blend)
					{
						const double t = Clamp((d - r) / blend, 0.0, 1.0);
						h = Lerp(f.elev, h, t * t * (3 - 2 * t));
					}
				}
				p.heights[(size_t)j * p.gw + i] = (float)h;
				pos[(size_t)j * (G + 1) + i] = LatLonToEcef(lat, lon, h);
				Vertex v;
				const V3 rel = pos[(size_t)j * (G + 1) + i] - p.originEcef;
				v.pos = Vec3((float)rel.x, (float)rel.y, (float)rel.z);
				v.uv = {(float)fu, (float)fv};
				const double edge = std::min(std::min(fu, 1 - fu), std::min(fv, 1 - fv));
				const float fade = (float)Clamp(edge / 0.06, 0.0, 1.0);
				v.col = Vec4{fade * fade * (3 - 2 * fade), (float)((lon + 180.0) / 360.0), (float)(0.5 - lat / 180.0), 0};
				md.v.push_back(v);
			}
		// normals from neighbouring positions
		for (int j = 0; j <= G; ++j)
			for (int i = 0; i <= G; ++i)
			{
				const V3 a = pos[(size_t)j * (G + 1) + std::min(i + 1, G)] - pos[(size_t)j * (G + 1) + std::max(i - 1, 0)];
				const V3 b = pos[(size_t)std::min(j + 1, G) * (G + 1) + i] - pos[(size_t)std::max(j - 1, 0) * (G + 1) + i];
				V3 nn = Cross(b, a).Norm();
				if (Dot(nn, pos[(size_t)j * (G + 1) + i]) < 0) nn = -nn;
				md.v[(size_t)j * (G + 1) + i].nrm = Vec3((float)nn.x, (float)nn.y, (float)nn.z);
			}
		for (int j = 0; j < G; ++j)
			for (int i = 0; i < G; ++i)
			{
				const unsigned a = j * (G + 1) + i, b = a + 1, c = a + G + 1, e = c + 1;
				md.idx.insert(md.idx.end(), {a, c, b, b, c, e});
			}
		p.mesh.Upload(md);
		p.radius = (LatLonToEcef(p.latN, p.lonW) - LatLonToEcef(p.latS, p.lonE)).Len() / 2;
		p.loaded = true;
		patches_.push_back(std::move(p));
	}
	// coarse first so finer patches draw on top
	std::stable_sort(patches_.begin(), patches_.end(), [](const TerrainPatch& a, const TerrainPatch& b) { return a.zoom < b.zoom; });
	std::printf("Loaded %zu photoreal site patches\n", patches_.size());
	return !patches_.empty();
}

double Terrain::HeightAt(double lat, double lon) const
{
	const TerrainPatch* best = nullptr;
	for (const auto& p : patches_)
		if (lat <= p.latN && lat >= p.latS && lon >= p.lonW && lon <= p.lonE && (!best || p.zoom > best->zoom)) best = &p;
	if (!best) return 0.0;
	const double fu = (lon - best->lonW) / (best->lonE - best->lonW);
	// latitude is not linear in v (mercator) but close enough inside a patch
	const double fv = (best->latN - lat) / (best->latN - best->latS);
	const int i = (int)Clamp(fu * (best->gw - 1), 0.0, best->gw - 1.0), j = (int)Clamp(fv * (best->gh - 1), 0.0, best->gh - 1.0);
	return best->heights[(size_t)j * best->gw + i];
}
