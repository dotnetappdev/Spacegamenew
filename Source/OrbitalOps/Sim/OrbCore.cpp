#include "OrbCore.h"
#include <algorithm>

namespace Orb
{
V3 SlewDir(const V3& a, const V3& b, double maxAngle)
{
	const double d = Clamp(Dot(a, b), -1.0, 1.0);
	const double ang = std::acos(d);
	if (ang <= maxAngle || ang < 1e-9) return b;
	V3 axis = Cross(a, b);
	if (axis.Len() < 1e-9) axis = std::fabs(a.x) < 0.9 ? Cross(a, V3(1, 0, 0)) : Cross(a, V3(0, 1, 0));
	axis = axis.Norm();
	const double c = std::cos(maxAngle), s = std::sin(maxAngle);
	return (a * c + Cross(axis, a) * s + axis * (Dot(axis, a) * (1 - c))).Norm();
}

double Interp(const std::vector<std::pair<double, double>>& table, double x)
{
	if (x <= table.front().first) return table.front().second;
	for (size_t i = 1; i < table.size(); ++i)
	{
		if (x <= table[i].first)
		{
			const auto& p0 = table[i - 1];
			const auto& p1 = table[i];
			return p0.second + (p1.second - p0.second) * (x - p0.first) / (p1.first - p0.first);
		}
	}
	return table.back().second;
}

double Gmst(double unixMs)
{
	const double jd = unixMs / 86400000.0 + 2440587.5;
	const double d = jd - 2451545.0;
	double deg = std::fmod(280.46061837 + 360.98564736629 * d, 360.0);
	if (deg < 0) deg += 360.0;
	return deg * kDeg;
}

V3 SunDirectionEci(double unixMs)
{
	const double n = unixMs / 86400000.0 + 2440587.5 - 2451545.0;
	const double L = (280.46 + 0.9856474 * n) * kDeg;
	const double g = (357.528 + 0.9856003 * n) * kDeg;
	const double lambda = L + (1.915 * std::sin(g) + 0.02 * std::sin(2 * g)) * kDeg;
	const double eps = 23.439 * kDeg;
	return V3(std::cos(lambda), std::cos(eps) * std::sin(lambda), std::sin(eps) * std::sin(lambda)).Norm();
}

V3 MoonPositionEci(double unixMs)
{
	const double d = unixMs / 86400000.0 + 2440587.5 - 2451545.0;
	const double L = (218.316 + 13.176396 * d) * kDeg;
	const double M = (134.963 + 13.064993 * d) * kDeg;
	const double F = (93.272 + 13.22935 * d) * kDeg;
	const double lon = L + 6.289 * kDeg * std::sin(M);
	const double lat = 5.128 * kDeg * std::sin(F);
	const double dist = (385001.0 - 20905.0 * std::cos(M)) * 1000.0;
	const double eps = 23.439 * kDeg;
	const double x = std::cos(lat) * std::cos(lon), y = std::cos(lat) * std::sin(lon), z = std::sin(lat);
	return V3(x, y * std::cos(eps) - z * std::sin(eps), y * std::sin(eps) + z * std::cos(eps)) * dist;
}

V3 LatLonToEcef(double latDeg, double lonDeg, double alt)
{
	const double la = latDeg * kDeg, lo = lonDeg * kDeg, r = kRe + alt;
	return {r * std::cos(la) * std::cos(lo), r * std::cos(la) * std::sin(lo), r * std::sin(la)};
}

void EcefToLatLon(const V3& p, double& latDeg, double& lonDeg, double& alt)
{
	const double r = p.Len();
	latDeg = std::asin(p.z / r) / kDeg;
	lonDeg = std::atan2(p.y, p.x) / kDeg;
	alt = r - kRe;
}

Enu LocalFrame(const V3& p)
{
	Enu f;
	f.up = p.Norm();
	V3 e = Cross(V3(0, 0, 1), f.up);
	if (e.Len() < 1e-9) e = V3(0, 1, 0);
	f.east = e.Norm();
	f.north = Cross(f.up, f.east);
	return f;
}

void Destination(double latDeg, double lonDeg, double bearingDeg, double dist, double& outLat, double& outLon)
{
	const double la = latDeg * kDeg, lo = lonDeg * kDeg, b = bearingDeg * kDeg, dd = dist / kRe;
	const double la2 = std::asin(std::sin(la) * std::cos(dd) + std::cos(la) * std::sin(dd) * std::cos(b));
	const double lo2 = lo + std::atan2(std::sin(b) * std::sin(dd) * std::cos(la), std::cos(dd) - std::sin(la) * std::sin(la2));
	outLat = la2 / kDeg;
	outLon = std::fmod(lo2 / kDeg + 540.0, 360.0) - 180.0;
}

double SurfaceDistance(const V3& a, const V3& b)
{
	return kRe * std::acos(Clamp(Dot(a.Norm(), b.Norm()), -1.0, 1.0));
}

double BearingDeg(const V3& from, const V3& to)
{
	const Enu f = LocalFrame(from);
	const V3 h = Reject(to - from, f.up);
	double deg = std::atan2(Dot(h, f.east), Dot(h, f.north)) / kDeg;
	if (deg < 0) deg += 360.0;
	return deg;
}

double Density(double h)
{
	if (h > 180000.0) return 0.0;
	if (h < 0) h = 0;
	return h < 25000.0 ? 1.225 * std::exp(-h / 8420.0) : 0.0395 * std::exp(-(h - 25000.0) / 6950.0);
}

double SpeedOfSound(double h)
{
	if (h < 11000.0) return 340.3 - 0.0041 * h;
	if (h < 20000.0) return 295.1;
	if (h < 47000.0) return 295.1 + (h - 20000.0) * 0.0012;
	return 327.0;
}

OrbitElems ComputeOrbit(const V3& r, const V3& v)
{
	OrbitElems o;
	const double rm = r.Len();
	const double energy = Dot(v, v) / 2.0 - kMu / rm;
	const V3 h = Cross(r, v);
	const double hm = h.Len();
	o.e = std::sqrt((std::max)(0.0, 1.0 + 2.0 * energy * hm * hm / (kMu * kMu)));
	o.inc = std::acos(Clamp(h.z / (hm > 0 ? hm : 1), -1.0, 1.0)) / kDeg;
	if (energy >= 0)
	{
		o.bound = false;
		o.a = -kMu / (2 * energy);
		o.apo = 1e12;
		o.peri = hm * hm / kMu / (1 + o.e) - kRe;
		o.period = 1e12;
		return o;
	}
	o.a = -kMu / (2 * energy);
	o.apo = o.a * (1 + o.e) - kRe;
	o.peri = o.a * (1 - o.e) - kRe;
	o.period = 2 * kPi * std::sqrt(o.a * o.a * o.a / kMu);
	return o;
}

static Site MakeSite(const char* id, const char* name, double lat, double lon, double elev, Site::EType type)
{
	Site s;
	s.id = id; s.name = name; s.lat = lat; s.lon = lon; s.elev = elev; s.type = type;
	return s;
}
static Site MakeRunway(const char* id, const char* name, double lat, double lon, double elev, double heading, double length, double width, bool tal)
{
	Site s = MakeSite(id, name, lat, lon, elev, Site::Runway);
	s.heading = heading; s.length = length; s.width = width; s.tal = tal;
	return s;
}

const std::vector<Site>& LaunchSites()
{
	static const std::vector<Site> sites = {
		MakeSite("LC-39A", "LC-39A - Kennedy Space Center, Florida", 28.6082, -80.6041, 0, Site::LaunchPad),
		MakeSite("SLC-40", "SLC-40 - Cape Canaveral SFS, Florida", 28.5618, -80.5772, 0, Site::LaunchPad),
		MakeSite("SLC-4E", "SLC-4E - Vandenberg SFB, California", 34.6321, -120.6106, 0, Site::LaunchPad),
	};
	return sites;
}

const std::vector<Site>& BoosterLandingSites()
{
	static std::vector<Site> sites;
	if (sites.empty())
	{
		sites.push_back(MakeSite("LZ-1", "Landing Zone 1 - Cape Canaveral (RTLS)", 28.4858, -80.5429, 0, Site::LandingPad));
		sites.push_back(MakeSite("LZ-2", "Landing Zone 2 - Cape Canaveral (RTLS)", 28.4876, -80.5448, 0, Site::LandingPad));
		Site lz4 = MakeSite("LZ-4", "Landing Zone 4 - Vandenberg (RTLS)", 34.6329, -120.6155, 0, Site::LandingPad);
		lz4.westCoast = true;
		sites.push_back(lz4);
		sites.push_back(MakeSite("ASOG", "Drone ship A Shortfall of Gravitas - Atlantic", 0, 0, 0, Site::DroneShip));
		sites.push_back(MakeSite("JRTI", "Drone ship Just Read the Instructions - Atlantic", 0, 0, 0, Site::DroneShip));
		Site oc = MakeSite("OCISLY", "Drone ship Of Course I Still Love You - Pacific", 0, 0, 0, Site::DroneShip);
		oc.westCoast = true;
		sites.push_back(oc);
	}
	return sites;
}

const std::vector<Site>& Runways()
{
	static const std::vector<Site> sites = {
		MakeRunway("KSC-15", "Kennedy Shuttle Landing Facility RWY 15", 28.6150, -80.6945, 3, 150, 4572, 91, false),
		MakeRunway("KSC-33", "Kennedy Shuttle Landing Facility RWY 33", 28.6150, -80.6945, 3, 330, 4572, 91, false),
		MakeRunway("EDW-22", "Edwards AFB RWY 22, California", 34.9055, -117.8837, 702, 220, 4572, 91, false),
		MakeRunway("WSSH-17", "White Sands Space Harbor RWY 17, New Mexico", 32.9431, -106.4197, 1206, 170, 10668, 91, false),
		MakeRunway("TAL-ZZA", "TAL - Zaragoza AB, Spain RWY 30L", 41.6662, -1.0415, 263, 302, 3718, 60, true),
		MakeRunway("TAL-MRN", "TAL - Moron AB, Spain RWY 20", 37.1749, -5.6159, 87, 200, 3597, 60, true),
		MakeRunway("TAL-IST", "TAL - Istres-Le Tube, France RWY 33", 43.5227, 4.9241, 24, 333, 3750, 60, true),
		MakeRunway("TAL-BGR", "TAL - Ben Guerir AB, Morocco RWY 18", 32.1210, -7.8828, 572, 180, 4200, 60, true),
	};
	return sites;
}

const Site* FindSite(const std::string& id)
{
	for (const auto* list : {&LaunchSites(), &BoosterLandingSites(), &Runways()})
		for (const Site& s : *list)
			if (s.id == id) return &s;
	return nullptr;
}
} // namespace Orb
