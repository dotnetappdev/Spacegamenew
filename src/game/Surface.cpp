#include "Surface.h"
#include "Terrain.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>

using namespace Orb;

namespace
{
// material ids (stored in vertex colour alpha / 10, see shaders/osm.frag)
enum Mat { MRoad = 0, MRunway = 1, MTaxiway = 2, MConcrete = 3, MAsphalt = 4, MWall = 5, MRoof = 6 };

struct Ctx
{
	const Terrain* terrain;
	double latC, lonC, mPerDegLat, mPerDegLon;
	V3 origin;
	Enu enu;
	MeshData md;
	double Ground(double x, double y) const
	{
		return terrain->HeightAt(latC + y / mPerDegLat, lonC + x / mPerDegLon);
	}
	Vec3 P(double x, double y, double h) const
	{
		const V3 p = LatLonToEcef(latC + y / mPerDegLat, lonC + x / mPerDegLon, h) - origin;
		return Vec3((float)p.x, (float)p.y, (float)p.z);
	}
	Vec3 Dir(double e, double n, double u) const
	{
		const V3 d = enu.east * e + enu.north * n + enu.up * u;
		return Vec3((float)d.x, (float)d.y, (float)d.z);
	}
	unsigned Add(const Vec3& p, const Vec3& n, float u, float v, float p0, float p1, int mat)
	{
		Vertex vx;
		vx.pos = p; vx.nrm = n; vx.uv = {u, v};
		vx.col = {p0, p1, 0, mat / 10.0f};
		md.v.push_back(vx);
		return (unsigned)md.v.size() - 1;
	}
};

struct P2 { double x, y; };

double Area(const std::vector<P2>& p)
{
	double a = 0;
	for (size_t i = 0, j = p.size() - 1; i < p.size(); j = i++) a += p[j].x * p[i].y - p[i].x * p[j].y;
	return a / 2;
}

/** Ear clipping for a simple polygon (CCW). Returns index triples. */
std::vector<int> Triangulate(const std::vector<P2>& p)
{
	std::vector<int> idx, out;
	for (int i = 0; i < (int)p.size(); ++i) idx.push_back(i);
	auto cross = [&](int a, int b, int c) { return (p[b].x - p[a].x) * (p[c].y - p[a].y) - (p[b].y - p[a].y) * (p[c].x - p[a].x); };
	auto inside = [&](int a, int b, int c, int q) {
		const double d1 = cross(a, b, q), d2 = cross(b, c, q), d3 = cross(c, a, q);
		return d1 >= 0 && d2 >= 0 && d3 >= 0;
	};
	int guard = 0;
	while (idx.size() > 3 && guard++ < 10000)
	{
		bool cut = false;
		const int n = (int)idx.size();
		for (int i = 0; i < n; ++i)
		{
			const int a = idx[(i + n - 1) % n], b = idx[i], c = idx[(i + 1) % n];
			if (cross(a, b, c) <= 1e-9) continue;
			bool ear = true;
			for (int k = 0; k < n && ear; ++k)
			{
				const int q = idx[k];
				if (q == a || q == b || q == c) continue;
				if (inside(a, b, c, q)) ear = false;
			}
			if (!ear) continue;
			out.insert(out.end(), {a, b, c});
			idx.erase(idx.begin() + i);
			cut = true;
			break;
		}
		if (!cut) break; // degenerate polygon: give up on the rest
	}
	if (idx.size() == 3) out.insert(out.end(), {idx[0], idx[1], idx[2]});
	return out;
}

void Flat(Ctx& c, const std::vector<P2>& poly, double lift, int mat, double topH = -1e9, float p0 = 0, float p1 = 0)
{
	// triangulate, then split long edges so the surface follows the ground
	const std::vector<int> tri = Triangulate(poly);
	std::vector<std::array<P2, 3>> tris;
	for (size_t i = 0; i + 2 < tri.size(); i += 3) tris.push_back({poly[tri[i]], poly[tri[i + 1]], poly[tri[i + 2]]});
	const double maxEdge = topH > -1e8 ? 1e9 : 35.0;
	for (int pass = 0; pass < 6; ++pass)
	{
		std::vector<std::array<P2, 3>> next;
		bool any = false;
		for (auto& t : tris)
		{
			auto len = [&](const P2& a, const P2& b) { return std::hypot(a.x - b.x, a.y - b.y); };
			if (std::max({len(t[0], t[1]), len(t[1], t[2]), len(t[2], t[0])}) > maxEdge && next.size() < 20000)
			{
				any = true;
				const P2 m01{(t[0].x + t[1].x) / 2, (t[0].y + t[1].y) / 2}, m12{(t[1].x + t[2].x) / 2, (t[1].y + t[2].y) / 2}, m20{(t[2].x + t[0].x) / 2, (t[2].y + t[0].y) / 2};
				next.push_back({t[0], m01, m20}); next.push_back({m01, t[1], m12}); next.push_back({m20, m12, t[2]}); next.push_back({m01, m12, m20});
			}
			else next.push_back(t);
		}
		tris.swap(next);
		if (!any) break;
	}
	const Vec3 up = c.Dir(0, 0, 1);
	for (auto& t : tris)
		for (int k = 0; k < 3; ++k)
		{
			const double h = topH > -1e8 ? topH : c.Ground(t[k].x, t[k].y) + lift;
			c.md.idx.push_back(c.Add(c.P(t[k].x, t[k].y, h), up, (float)t[k].x, (float)t[k].y, p0, p1, mat));
		}
}

void Ribbon(Ctx& c, std::vector<P2> line, double width, int mat, double lift)
{
	// resample so the ribbon follows the terrain
	std::vector<P2> pts;
	for (size_t i = 0; i + 1 < line.size(); ++i)
	{
		const double L = std::hypot(line[i + 1].x - line[i].x, line[i + 1].y - line[i].y);
		const int n = std::max(1, (int)std::ceil(L / 15.0));
		for (int k = 0; k < n; ++k) pts.push_back({line[i].x + (line[i + 1].x - line[i].x) * k / n, line[i].y + (line[i + 1].y - line[i].y) * k / n});
	}
	pts.push_back(line.back());
	if (pts.size() < 2) return;
	double total = 0;
	for (size_t i = 1; i < pts.size(); ++i) total += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
	const Vec3 up = c.Dir(0, 0, 1);
	const double hw = width / 2;
	double s = 0;
	unsigned prevL = 0, prevR = 0;
	for (size_t i = 0; i < pts.size(); ++i)
	{
		const P2 a = pts[i > 0 ? i - 1 : i], b = pts[i + 1 < pts.size() ? i + 1 : i];
		double dx = b.x - a.x, dy = b.y - a.y;
		const double l = std::hypot(dx, dy);
		if (l < 1e-6) continue;
		dx /= l; dy /= l;
		if (i > 0) s += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
		const double nx = -dy, ny = dx;
		const P2 L{pts[i].x + nx * hw, pts[i].y + ny * hw}, R{pts[i].x - nx * hw, pts[i].y - ny * hw};
		const double g = c.Ground(pts[i].x, pts[i].y) + lift;
		const unsigned il = c.Add(c.P(L.x, L.y, g), up, (float)hw, (float)s, (float)width, (float)total, mat);
		const unsigned ir = c.Add(c.P(R.x, R.y, g), up, (float)-hw, (float)s, (float)width, (float)total, mat);
		if (i > 0) c.md.idx.insert(c.md.idx.end(), {prevL, prevR, ir, prevL, ir, il});
		prevL = il; prevR = ir;
	}
}

void Building(Ctx& c, std::vector<P2> poly, double height, double minH, int seed)
{
	if (poly.size() < 3) return;
	if (Area(poly) < 0) std::reverse(poly.begin(), poly.end());
	double gmin = 1e9;
	for (auto& p : poly) gmin = std::min(gmin, c.Ground(p.x, p.y));
	const double base = gmin + minH - (minH > 0 ? 0 : 0.6), top = gmin + height;
	const float var = (float)((seed * 2654435761u % 1000) / 1000.0);
	double per = 0;
	for (size_t i = 0; i < poly.size(); ++i)
	{
		const P2 a = poly[i], b = poly[(i + 1) % poly.size()];
		const double L = std::hypot(b.x - a.x, b.y - a.y);
		if (L < 0.05) continue;
		const Vec3 n = c.Dir((b.y - a.y) / L, -(b.x - a.x) / L, 0);
		const float h0 = (float)(base - gmin), h1 = (float)(top - gmin);
		const unsigned i0 = c.Add(c.P(a.x, a.y, base), n, (float)per, h0, (float)height, var, MWall);
		const unsigned i1 = c.Add(c.P(b.x, b.y, base), n, (float)(per + L), h0, (float)height, var, MWall);
		const unsigned i2 = c.Add(c.P(b.x, b.y, top), n, (float)(per + L), h1, (float)height, var, MWall);
		const unsigned i3 = c.Add(c.P(a.x, a.y, top), n, (float)per, h1, (float)height, var, MWall);
		c.md.idx.insert(c.md.idx.end(), {i0, i1, i2, i0, i2, i3});
		per += L;
	}
	Flat(c, poly, 0, MRoof, top, (float)height, var);
}
} // namespace

void Surface::Load(const std::string& dir, const Terrain& terrain)
{
	// site patches plus extra areas listed in osm_extra.txt (id latS latN lonW lonE)
	std::vector<TerrainPatch> list;
	for (const TerrainPatch& tp : const_cast<Terrain&>(terrain).Patches())
	{
		TerrainPatch t;
		t.id = tp.id; t.latN = tp.latN; t.latS = tp.latS; t.lonW = tp.lonW; t.lonE = tp.lonE; t.radius = tp.radius;
		list.push_back(t);
	}
	{
		std::ifstream ex(dir + "/osm_extra.txt");
		TerrainPatch t;
		while (ex >> t.id >> t.latS >> t.latN >> t.lonW >> t.lonE)
		{
			t.radius = (LatLonToEcef(t.latN, t.lonW, 0) - LatLonToEcef(t.latS, t.lonE, 0)).Len() / 2;
			list.push_back(t);
		}
	}
	for (const TerrainPatch& tp : list)
	{
		std::ifstream f(dir + "/" + tp.id + "_osm.txt");
		if (!f) continue;
		SurfaceSite site;
		site.id = tp.id;
		Ctx c;
		c.terrain = &terrain;
		c.latC = (tp.latN + tp.latS) / 2;
		c.lonC = (tp.lonW + tp.lonE) / 2;
		c.mPerDegLat = kRe * kDeg;
		c.mPerDegLon = kRe * kDeg * std::cos(c.latC * kDeg);
		c.origin = LatLonToEcef(c.latC, c.lonC, 0);
		c.enu = LocalFrame(c.origin);
		std::string line;
		int seed = 1;
		while (std::getline(f, line))
		{
			if (line.empty() || line[0] == '#') continue;
			std::istringstream ss(line);
			char t;
			ss >> t;
			double a = 0, b = 0;
			int kind = 0, n = 0;
			if (t == 'B') ss >> a >> b >> n;
			else if (t == 'R') ss >> a >> kind >> n;
			else if (t == 'A') ss >> kind >> n;
			else continue;
			std::vector<P2> pts;
			for (int i = 0; i < n; ++i)
			{
				double la, lo;
				if (!(ss >> la >> lo)) break;
				pts.push_back({(lo - c.lonC) * c.mPerDegLon, (la - c.latC) * c.mPerDegLat});
			}
			if ((int)pts.size() != n || n < 2) continue;
			if (t == 'B')
			{
				// pad structures (towers, service structures) are modelled by the game: skip OSM blocks there
				double cx = 0, cy = 0;
				for (auto& p : pts) { cx += p.x; cy += p.y; }
				cx /= pts.size(); cy /= pts.size();
				const double clat = c.latC + cy / c.mPerDegLat, clon = c.lonC + cx / c.mPerDegLon;
				bool skip = false;
				for (const auto* list : {&LaunchSites(), &BoosterLandingSites()})
					for (const Site& st : *list)
					{
						const double dx = (clon - st.lon) * c.mPerDegLon, dy = (clat - st.lat) * c.mPerDegLat;
						if (std::hypot(dx, dy) < (st.type == Site::LaunchPad ? 110.0 : 60.0)) skip = true;
					}
				if (skip) continue;
				Building(c, pts, a, b, seed++);
				site.buildings++;
			}
			else if (t == 'R')
			{
				const int mat = kind == 2 ? MRunway : (kind == 3 ? MTaxiway : MRoad);
				Ribbon(c, pts, a, mat, kind == 2 ? 0.45 : (kind == 3 ? 0.38 : (kind == 1 ? 0.32 : 0.28)));
				site.lines++;
			}
			else
			{
				if (n < 3) continue;
				if (Area(pts) < 0) std::reverse(pts.begin(), pts.end());
				Flat(c, pts, kind == 0 ? 0.22 : 0.2, kind == 0 ? MConcrete : MAsphalt);
				site.areas++;
			}
		}
		if (c.md.v.empty()) continue;
		site.originEcef = c.origin;
		site.radius = tp.radius;
		site.mesh.Upload(c.md);
		std::printf("Surface %s: %d buildings, %d roads/runways, %d areas, %zu triangles\n", site.id.c_str(), site.buildings, site.lines, site.areas, c.md.idx.size() / 3);
		sites_.push_back(std::move(site));
	}
}
