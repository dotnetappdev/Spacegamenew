// OrbitalOps simulation core: math, Earth model and real-world sites.
// Plain C++ (no Unreal dependencies) so it can be unit-tested headless.
#pragma once
#include <cmath>
#include <string>
#include <vector>

namespace Orb
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kMu = 3.986004418e14;   // m^3/s^2
constexpr double kRe = 6371000.0;        // m (spherical Earth)
constexpr double kOmega = 7.2921159e-5;  // rad/s
constexpr double kG0 = 9.80665;

struct V3
{
	double x = 0, y = 0, z = 0;
	V3() = default;
	V3(double ax, double ay, double az) : x(ax), y(ay), z(az) {}
	V3 operator+(const V3& o) const { return {x + o.x, y + o.y, z + o.z}; }
	V3 operator-(const V3& o) const { return {x - o.x, y - o.y, z - o.z}; }
	V3 operator*(double s) const { return {x * s, y * s, z * s}; }
	V3 operator/(double s) const { return {x / s, y / s, z / s}; }
	V3 operator-() const { return {-x, -y, -z}; }
	V3& operator+=(const V3& o) { x += o.x; y += o.y; z += o.z; return *this; }
	V3& operator-=(const V3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
	double Len() const { return std::sqrt(x * x + y * y + z * z); }
	V3 Norm() const { const double l = Len(); return l > 0 ? V3(x / l, y / l, z / l) : V3(0, 0, 1); }
};
inline double Dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 Cross(const V3& a, const V3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline V3 Reject(const V3& a, const V3& n) { return a - n * Dot(a, n); }
inline double Clamp(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline double Lerp(double a, double b, double t) { return a + (b - a) * t; }
inline V3 RotZ(const V3& p, double a) { const double c = std::cos(a), s = std::sin(a); return {c * p.x - s * p.y, s * p.x + c * p.y, p.z}; }
/** Rotate unit a toward unit b by at most maxAngle radians. */
V3 SlewDir(const V3& a, const V3& b, double maxAngle);
/** Piecewise-linear lookup in a table of (x,y) pairs sorted by x. */
double Interp(const std::vector<std::pair<double, double>>& table, double x);

// ---- Earth ----
double Gmst(double unixMs);
V3 SunDirectionEci(double unixMs);
V3 MoonPositionEci(double unixMs);
V3 LatLonToEcef(double latDeg, double lonDeg, double alt = 0);
void EcefToLatLon(const V3& p, double& latDeg, double& lonDeg, double& alt);
struct Enu { V3 east, north, up; };
Enu LocalFrame(const V3& p);
void Destination(double latDeg, double lonDeg, double bearingDeg, double dist, double& outLat, double& outLon);
double SurfaceDistance(const V3& a, const V3& b);
double BearingDeg(const V3& from, const V3& to);
double Density(double h);
double SpeedOfSound(double h);

struct OrbitElems { double a = 0, e = 0, apo = 0, peri = 0, inc = 0, period = 0; bool bound = true; };
OrbitElems ComputeOrbit(const V3& r, const V3& v);

// ---- Sites ----
struct Site
{
	std::string id, name;
	double lat = 0, lon = 0, elev = 0;
	double heading = 0, length = 0, width = 0; // runways only
	enum EType { LaunchPad, LandingPad, DroneShip, Runway } type = LaunchPad;
	bool westCoast = false;
	bool tal = false;
};
const std::vector<Site>& LaunchSites();
const std::vector<Site>& BoosterLandingSites();
const std::vector<Site>& Runways();
const Site* FindSite(const std::string& id);

constexpr double kIssInc = 51.64;
constexpr double kIssAlt = 418000.0;
} // namespace Orb
