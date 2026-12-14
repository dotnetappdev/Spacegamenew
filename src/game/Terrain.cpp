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
		// alpha = distance from no-data (black) pixels, so imagery gaps fade softly into the coarser level
		auto feather = [](unsigned char* px, int w, int h) {
			std::vector<float> d((size_t)w * h);
			bool any = false;
			for (size_t i = 0; i < d.size(); ++i)
			{
				const bool invalid = px[i * 4] + px[i * 4 + 1] + px[i * 4 + 2] < 24;
				d[i] = invalid ? 0.0f : 1e9f;
				any |= invalid;
			}
			if (!any) return;
			// two-pass chamfer distance transform
			for (int y = 0; y < h; ++y)
				for (int x = 0; x < w; ++x)
				{
					float& v = d[(size_t)y * w + x];
					if (x > 0) v = std::min(v, d[(size_t)y * w + x - 1] + 1.0f);
					if (y > 0) v = std::min(v, d[(size_t)(y - 1) * w + x] + 1.0f);
					if (x > 0 && y > 0) v = std::min(v, d[(size_t)(y - 1) * w + x - 1] + 1.414f);
					if (x + 1 < w && y > 0) v = std::min(v, d[(size_t)(y - 1) * w + x + 1] + 1.414f);
				}
			for (int y = h - 1; y >= 0; --y)
				for (int x = w - 1; x >= 0; --x)
				{
					float& v = d[(size_t)y * w + x];
					if (x + 1 < w) v = std::min(v, d[(size_t)y * w + x + 1] + 1.0f);
					if (y + 1 < h) v = std::min(v, d[(size_t)(y + 1) * w + x] + 1.0f);
					if (x + 1 < w && y + 1 < h) v = std::min(v, d[(size_t)(y + 1) * w + x + 1] + 1.414f);
					if (x > 0 && y + 1 < h) v = std::min(v, d[(size_t)(y + 1) * w + x - 1] + 1.414f);
				}
			const float band = std::max(16.0f, w / 10.0f);
			for (size_t i = 0; i < d.size(); ++i)
			{
				const float t = std::min(1.0f, d[i] / band);
				px[i * 4 + 3] = (unsigned char)(255.0f * t * t * (3 - 2 * t));
			}
		};
		if (!p.imagery.LoadFile(dir + "/" + Field(o, "image"), true, true, true, maxTexSize, feather)) continue;

		{
			// deep water mask from bathymetry: open ocean gets uniform shading so mosaic seams in the water vanish
			std::vector<unsigned char> m((size_t)dw * dh);
			for (size_t i = 0; i < m.size(); ++i)
			{
				const double hh = dem[i] * demScale + demOffset;
				// coarse satellite mosaics have strong seams even in shallow water; aerial levels keep the surf zone
				m[i] = (unsigned char)(255.0 * (p.zoom <= 12 ? Clamp((-hh - 0.5) / 4.0, 0.0, 1.0) : Clamp((-hh - 3.0) / 25.0, 0.0, 1.0)));
			}
			glGenTextures(1, &p.water.id);
			glBindTexture(GL_TEXTURE_2D, p.water.id);
			glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
			glTexImage2D(GL_TEXTURE_2D, 0, GL_R8, dw, dh, 0, GL_RED, GL_UNSIGNED_BYTE, m.data());
			glGenerateMipmap(GL_TEXTURE_2D);
			glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
			glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
			glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
			glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
			p.water.w = dw; p.water.h = dh;
		}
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
				// rounded-rectangle fade; coarse levels fade over a wide band so their colour blends into the globe
				const double ex = std::fabs(fu - 0.5) * 2, ey = std::fabs(fv - 0.5) * 2;
				const double rr = std::pow(std::pow(ex, 4.0) + std::pow(ey, 4.0), 0.25);
				const double band = p.zoom <= 9 ? 0.45 : (p.zoom <= 12 ? 0.3 : (p.zoom <= 14 ? 0.18 : 0.12));
				const float fade = (float)Clamp((1.0 - rr) / band, 0.0, 1.0);
				v.col = Vec4{fade * fade * (3 - 2 * fade), (float)((lon + 180.0) / 360.0), (float)(0.5 - lat / 180.0), 0};
				md.v.push_back(v);
				p.vertLatLon.push_back({lat, lon});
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
		p.pending = std::move(md);
		p.radius = (LatLonToEcef(p.latN, p.lonW) - LatLonToEcef(p.latS, p.lonE)).Len() / 2;
		p.loaded = true;
		patches_.push_back(std::move(p));
	}
	// coarse first so finer patches draw on top
	std::stable_sort(patches_.begin(), patches_.end(), [](const TerrainPatch& a, const TerrainPatch& b) { return a.zoom < b.zoom; });
	// Where a finer level fully covers a coarser one, sink the coarse surface so its (lower resolution,
	// differently interpolated) heights can never poke through the detailed imagery at grazing angles.
	auto band = [](int z) { return z <= 9 ? 0.45 : (z <= 12 ? 0.3 : (z <= 14 ? 0.18 : 0.12)); };
	for (TerrainPatch& P : patches_)
	{
		for (size_t k = 0; k < P.pending.v.size(); ++k)
		{
			const double lat = P.vertLatLon[k].first, lon = P.vertLatLon[k].second;
			double cover = 0;
			for (const TerrainPatch& Q : patches_)
			{
				if (Q.zoom <= P.zoom) continue;
				if (lon < Q.lonW || lon > Q.lonE || lat < Q.latS || lat > Q.latN) continue;
				const double fu = (lon - Q.lonW) / (Q.lonE - Q.lonW), fv = (Q.latN - lat) / (Q.latN - Q.latS);
				const double ex = std::fabs(fu - 0.5) * 2, ey = std::fabs(fv - 0.5) * 2;
				const double rr = std::pow(std::pow(ex, 4.0) + std::pow(ey, 4.0), 0.25);
				cover = std::max(cover, Clamp((1.0 - band(Q.zoom) * 0.5 - rr) / 0.05, 0.0, 1.0));
			}
			if (cover <= 0) continue;
			Vertex& v = P.pending.v[k];
			const V3 world = P.originEcef + V3(v.pos.x, v.pos.y, v.pos.z);
			const V3 rel = world - world.Norm() * (60.0 * cover) - P.originEcef;
			v.pos = Vec3((float)rel.x, (float)rel.y, (float)rel.z);
		}
		P.mesh.Upload(P.pending);
		P.pending = MeshData();
		P.vertLatLon.clear();
		P.vertLatLon.shrink_to_fit();
	}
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
