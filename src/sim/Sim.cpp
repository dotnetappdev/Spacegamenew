// OrbitalOps flight simulation and mission guidance.
#include "Sim.h"
#include <algorithm>
#include <cstdio>

namespace Orb
{
// ----------------------------------------------------------------------------
// Vehicle data (approximate public figures)
// ----------------------------------------------------------------------------
namespace Data
{
// Two-stage reusable kerolox rocket ("Falcon-class")
constexpr double kS1Dry = 25600, kS1Prop = 395700;
constexpr double kS2Dry = 4000, kS2Prop = 92670;
constexpr double kFairing = 1900;
constexpr double kStarlinkStack = 14500;
constexpr double kCargoCapsule = 12000;
inline EngineSpec Merlin(int n) { return {n, 845000, 914000, 282, 311, 0.40}; }
inline EngineSpec MVac() { return {1, 600000, 981000, 200, 348, 0.39}; }
inline EngineSpec Draco() { return {8, 0, 400, 1, 300, 1.0}; }

// Space Shuttle
constexpr double kOrbiterDry = 78000, kShuttlePayload = 12000, kOmsProp = 10800;
constexpr double kEtDry = 26500, kEtProp = 735000;
constexpr double kSrbDry = 87000, kSrbProp = 503000; // each
inline EngineSpec Ssme() { return {3, 1860000, 2279000, 366, 452, 0.67}; }
inline EngineSpec Oms() { return {2, 0, 26700, 1, 316, 1.0}; }
} // namespace Data

const char* StateName(State s)
{
	switch (s)
	{
	case State::Pad: return "ON PAD";
	case State::Flight: return "FLIGHT";
	case State::Landed: return "LANDED";
	case State::Crashed: return "LOST";
	case State::Splashed: return "SPLASHDOWN";
	case State::Docked: return "DOCKED";
	case State::Rollout: return "ROLLOUT";
	case State::Stopped: return "WHEELS STOP";
	}
	return "";
}

// ----------------------------------------------------------------------------
// Guidance helpers
// ----------------------------------------------------------------------------
static V3 InPlaneDir(const V3& up, const V3& planeN, double pitchRad)
{
	const V3 h = Cross(planeN, up).Norm();
	return (h * std::cos(pitchRad) + up * std::sin(pitchRad)).Norm();
}

static V3 PlaneNormalFromAzimuth(const V3& rEci, double azDeg)
{
	const Enu f = LocalFrame(rEci);
	const double a = azDeg * kDeg;
	const V3 d = f.east * std::sin(a) + f.north * std::cos(a);
	return Cross(f.up, d).Norm();
}

static double LaunchAzimuth(double latDeg, double incDeg, bool southward)
{
	double s = std::cos(incDeg * kDeg) / std::cos(latDeg * kDeg);
	s = Clamp(s, -1.0, 1.0);
	const double az = std::asin(s) / kDeg; // northward solution
	return southward ? 180.0 - az : az;
}

/** Horizontal distance vector (ECI, at body) from predicted impact to target. */
static V3 MissVectorEci(const World& w, const Body& b, const V3& impactEcef, const V3& targetEcef)
{
	const V3 errEcef = targetEcef - impactEcef;
	const V3 errEci = RotZ(errEcef, w.Theta(w.t));
	return Reject(errEci, b.r.Norm());
}

/** Shared state of a closed-loop "hold altitude, build horizontal speed" upper-stage guidance. */
static V3 InsertionSteer(const World& w, const Body& b, const V3& planeN, double targetAlt, double thrustAccel)
{
	// Terminal guidance: reach target altitude with zero vertical rate when horizontal speed reaches circular.
	const V3 up = b.r.Norm();
	const double rm = b.r.Len();
	const double h = rm - kRe;
	const double vr = Dot(b.v, up);
	const double vh = Reject(b.v, up).Len();
	const double g = kMu / (rm * rm);
	const double vCirc = std::sqrt(kMu / (kRe + targetAlt));
	const double aT = (std::max)(thrustAccel, 0.1);
	const double ve = b.eng.ispVac * kG0;
	const double dv = (std::max)(vCirc - vh, 1.0) + std::fabs(vr) * 0.3;
	const double tgo = Clamp(ve / aT * (1.0 - std::exp(-dv / ve)), 5.0, 900.0);
	const double hErr = targetAlt - h;
	const double arCmd = 6.0 * hErr / (tgo * tgo) - 4.0 * vr / tgo + g - vh * vh / rm;
	const double s = Clamp(arCmd / aT, -0.45, 0.85);
	(void)w;
	return InPlaneDir(up, planeN, std::asin(s));
}

static double ThrustAccelOf(const Body& b)
{
	const double pr = Clamp(Density(b.Altitude()) / 1.225, 0.0, 1.0);
	const double tEng = Lerp(b.eng.thrustVac, b.eng.thrustSL, pr) * b.enginesOn * b.throttle;
	return (tEng + b.extraThrust) / b.Mass();
}

/** Burns along a direction until done() returns true. Returns true when finished. */
struct BurnHelper
{
	static void Fire(Body& b, const V3& dir, int engines, double throttle = 1.0)
	{
		b.att = SlewDir(b.att, dir, 0.05);
		b.thrustDir = b.att;
		const bool aligned = Dot(b.att, dir) > 0.995;
		b.enginesOn = aligned ? engines : 0;
		b.throttle = aligned ? throttle : 0;
	}
	static void Cut(Body& b) { b.enginesOn = 0; b.throttle = 0; }
};

// ----------------------------------------------------------------------------
// Controller defaults
// ----------------------------------------------------------------------------
void Controller::OnGround(World& w, Body& b)
{
	double lat, lon, alt;
	EcefToLatLon(w.EciToEcef(b.r), lat, lon, alt);
	b.padEcef = LatLonToEcef(lat, lon, GroundElevation(w, b));
	const double vImpact = w.AirVelocity(b).Len();
	if (b.chute && vImpact < 40)
	{
		b.state = State::Splashed;
		w.Log(b.name + " splashdown", b.id);
	}
	else
	{
		b.state = State::Crashed;
		if (b.kind == Kind::Fairing || b.kind == Kind::SRB || b.kind == Kind::ExternalTank || b.kind == Kind::Stage2)
			w.Log(b.name + " impact", b.id);
		else
			w.Log(b.name + " LOST - impact at " + std::to_string((int)vImpact) + " m/s", b.id);
	}
	b.enginesOn = 0;
	b.extraThrust = 0;
}

// Passive debris: fairings, SRBs, external tank, spent stages.
class DebrisCtrl : public Controller
{
public:
	double chuteAlt = 0;     // deploy parachutes below this altitude (0 = none)
	double chuteCdA = 0;
	double breakupAlt = 0;   // burns up / breaks apart below this (0 = never)
	double spin = 0.0;
	void Update(World& w, Body& b, double dt) override
	{
		const V3 vAir = w.AirVelocity(b);
		const double h = b.Altitude();
		b.enginesOn = 0;
		// tumble slowly / weathervane in the air
		if (Density(h) > 1e-5 && vAir.Len() > 1) b.att = SlewDir(b.att, (-vAir).Norm(), 0.2 * dt);
		else b.att = SlewDir(b.att, Cross(b.att, b.r.Norm()).Norm(), spin * dt);
		if (chuteAlt > 0 && !b.chute && h < chuteAlt && vAir.Len() < 300)
		{
			b.chute = true;
			b.cdA = chuteCdA;
			w.Log(b.name + " parachutes deployed", b.id);
		}
		if (breakupAlt > 0 && h < breakupAlt && Dot(b.v, b.r) < 0 && vAir.Len() > 2000)
		{
			b.state = State::Crashed;
			double lat, lon, alt;
			EcefToLatLon(w.EciToEcef(b.r), lat, lon, alt);
			b.padEcef = LatLonToEcef(lat, lon, 0);
			w.Log(b.name + " breakup during reentry", b.id);
		}
	}
};

// ----------------------------------------------------------------------------
// ISS rendezvous (phasing -> Hohmann -> proximity operations -> docking)
// ----------------------------------------------------------------------------
class Rendezvous
{
public:
	enum Phase { Phasing, TiBurn, Transfer, Circ, ProxOps, Docked } phase = Phasing;
	double prevD = 1e9;
	int engines = 2;
	bool isShuttle = true;
	V3 p0;            // LVLH start offset
	double proxT0 = 0, proxDur = 0;
	int proxStage = 0;
	V3 dockOffset{20, 0, 0};

	static void Lvlh(const Body& iss, V3& x, V3& y, V3& z)
	{
		y = iss.r.Norm();
		z = Cross(iss.r, iss.v).Norm();
		x = Cross(y, z).Norm();
	}
	static V3 ToLvlh(const Body& iss, const V3& p)
	{
		V3 x, y, z;
		Lvlh(iss, x, y, z);
		const V3 d = p - iss.r;
		return {Dot(d, x), Dot(d, y), Dot(d, z)};
	}
	static V3 FromLvlh(const Body& iss, const V3& l)
	{
		V3 x, y, z;
		Lvlh(iss, x, y, z);
		return iss.r + x * l.x + y * l.y + z * l.z;
	}

	const char* Name() const
	{
		switch (phase)
		{
		case Phasing: return "PHASING";
		case TiBurn: return "TI BURN";
		case Transfer: return "TRANSFER";
		case Circ: return "CIRC BURN";
		case ProxOps: return "PROX OPS";
		case Docked: return "DOCKED";
		}
		return "";
	}

	/** Returns true once docked. */
	bool Update(World& w, Body& b, double dt)
	{
		Body* iss = w.Find(w.issId);
		if (!iss) return false;
		const double rIss = iss->r.Len();
		const V3 up = b.r.Norm();
		const V3 pro = b.v.Norm();
		switch (phase)
		{
		case Phasing:
		{
			BurnHelper::Cut(b);
			b.att = SlewDir(b.att, pro, 0.02);
			const V3 n = Cross(iss->r, iss->v).Norm();
			const double phi = std::atan2(Dot(Cross(b.r, iss->r), n), Dot(b.r, iss->r));
			const double at = (b.r.Len() + rIss) / 2;
			const double tTransfer = kPi * std::sqrt(at * at * at / kMu);
			const double nIss = std::sqrt(kMu / (rIss * rIss * rIss));
			const double phiReq = kPi - nIss * tTransfer;
			double d = phi - phiReq;
			while (d > kPi) d -= 2 * kPi;
			while (d <= -kPi) d += 2 * kPi;
			if (prevD < 1e8 && prevD > 0 && d <= 0 && prevD < 0.5)
			{
				phase = TiBurn;
				w.Log(b.name + ": TI burn - raising orbit to ISS altitude", b.id);
				w.Mark("TI BURN");
			}
			prevD = d;
			break;
		}
		case TiBurn:
		{
			BurnHelper::Fire(b, pro, engines);
			if (ComputeOrbit(b.r, b.v).apo >= rIss - kRe - 300)
			{
				BurnHelper::Cut(b);
				phase = Transfer;
			}
			break;
		}
		case Transfer:
			BurnHelper::Cut(b);
			b.att = SlewDir(b.att, pro, 0.02);
			if (Dot(b.v, up) <= 0.5)
			{
				phase = Circ;
				w.Log(b.name + ": circularisation burn", b.id);
			}
			break;
		case Circ:
		{
			BurnHelper::Fire(b, pro, engines);
			const OrbitElems o = ComputeOrbit(b.r, b.v);
			if (o.peri >= rIss - kRe - 2500 || o.apo > rIss - kRe + 6000)
			{
				BurnHelper::Cut(b);
				phase = ProxOps;
				p0 = ToLvlh(*iss, b.r);
				proxT0 = w.t;
				proxStage = 0;
				proxDur = Clamp(p0.Len() / 6.0, 900.0, 6000.0);
				char buf[128];
				std::snprintf(buf, sizeof buf, "%s: proximity operations, range %.1f km", b.name.c_str(), p0.Len() / 1000);
				w.Log(buf, b.id);
				w.Mark("PROX OPS");
			}
			break;
		}
		case ProxOps:
		{
			BurnHelper::Cut(b);
			const V3 wp = isShuttle ? V3(0, -180, 0) : V3(200, 0, 0); // R-bar for shuttle, V-bar for capsule
			V3 a, c;
			double dur;
			if (proxStage == 0) { a = p0; c = wp; dur = proxDur; }
			else { a = wp; c = dockOffset; dur = 900; }
			double s = Clamp((w.t - proxT0) / dur, 0.0, 1.0);
			const double e = s * s * (3 - 2 * s);
			V3 l = a + (c - a) * e;
			if (proxStage == 1 && isShuttle)
			{
				// swing from R-bar to V-bar in front of the station
				const double ang = e * kPi / 2;
				l = V3(std::sin(ang) * Lerp(180, dockOffset.x, e), -std::cos(ang) * Lerp(180, 0, e), 0);
			}
			b.r = FromLvlh(*iss, l);
			b.v = iss->v;
			V3 x, y, z;
			Lvlh(*iss, x, y, z);
			const V3 toIss = (iss->r - b.r).Norm();
			if (isShuttle)
			{
				b.att = SlewDir(b.att, y, 0.01);            // nose to zenith
				if (proxStage == 1) b.roll = 0;
			}
			else b.att = SlewDir(b.att, toIss, 0.02);
			if (s >= 1.0)
			{
				if (proxStage == 0)
				{
					proxStage = 1;
					proxT0 = w.t;
					if (isShuttle) { w.Log(b.name + ": R-bar pitch maneuver (RPM) for tile inspection", b.id); }
					else w.Log(b.name + ": holding at 200 m, go for final approach", b.id);
				}
				else
				{
					phase = Docked;
					b.state = State::Docked;
					b.dockedTo = iss->id;
					b.padEcef = l; // LVLH offset
					w.Log(b.name + ": contact and capture - docked to ISS", b.id);
					w.Mark("DOCKING");
					return true;
				}
			}
			break;
		}
		case Docked: return true;
		}
		(void)dt;
		return false;
	}
};

class CapsuleCtrl : public Controller
{
public:
	Rendezvous rv;
	CapsuleCtrl() { rv.isShuttle = false; rv.engines = 8; rv.dockOffset = V3(21.15, -6.07, 0); } // nose port on IDA-2
	void Update(World& w, Body& b, double dt) override { b.phase = rv.Name(); rv.Update(w, b, dt); }
};

// ----------------------------------------------------------------------------
// Falcon-class two-stage rocket
// ----------------------------------------------------------------------------
class BoosterCtrl : public Controller
{
public:
	enum Phase { Flip, Boostback, Coast, EntryBurn, Aero, LandingBurn, Done } phase = Flip;
	double phaseT = 0;
	V3 target;           // ECEF
	std::string targetName;
	bool ship = false;
	double padRadius = 45;
	double predictTimer = 0;
	V3 lastImpact;
	double lastMiss = 1e12;
	double bestMiss = 1e12;
	double entryStartSpeed = 0;
	V3 boostDir;
	bool predicted = false;

	void Predict(World& w, Body& b)
	{
		V3 imp;
		double ti;
		const bool beforeEntry = phase == Flip || phase == Boostback || phase == Coast;
		const double eb = beforeEntry ? 3 * b.eng.thrustSL / (b.Mass() - (b.phase == "BOOSTBACK" ? 0 : 0)) : 0;
		if (w.PredictImpact(b.r, b.v, b.cdA / b.Mass(), w.t, imp, ti, eb))
		{
			lastImpact = imp;
			predicted = true;
		}
	}

	std::string Hint(const World& w, const Body& b) const override
	{
		if (phase != LandingBurn && phase != Aero) return {};
		const double hg = b.Altitude() - GroundElevation(w, b);
		const double vz = Dot(w.AirVelocity(b), b.r.Norm());
		const double g = kMu / Dot(b.r, b.r);
		const double need = (vz * vz) / (2 * (std::max)(hg, 1.0)) + g;
		const double tMax = b.eng.thrustSL * 1;
		char buf[96];
		std::snprintf(buf, sizeof buf, "SUGGESTED THROTTLE %3.0f%%", Clamp(need * b.Mass() / tMax, 0.0, 1.5) * 100);
		return buf;
	}

	void Update(World& w, Body& b, double dt) override
	{
		phaseT += dt;
		const V3 vAir = w.AirVelocity(b);
		const V3 up = b.r.Norm();
		const double h = b.Altitude();
		const double speed = vAir.Len();
		predictTimer -= dt;
		switch (phase)
		{
		case Flip:
		{
			b.phase = "FLIP";
			b.enginesOn = 0;
			if (predictTimer <= 0) { Predict(w, b); predictTimer = 0.5; }
			const V3 miss = MissVectorEci(w, b, lastImpact, target);
			boostDir = miss.Len() > 1 ? miss.Norm() : (-Reject(b.v, up)).Norm();
			b.att = SlewDir(b.att, boostDir, 0.35 * dt);
			if (phaseT > 6) b.gridFins = true;
			if (Dot(b.att, boostDir) > 0.995 || phaseT > 20)
			{
				const double missLen = SurfaceDistance(lastImpact, target);
				phaseT = 0;
				if (missLen < 1500)
				{
					phase = Coast;
					w.Log("Booster: on target, boostback not required", b.id);
				}
				else
				{
					phase = Boostback;
					w.Log("Booster: boostback burn startup", b.id);
					w.Mark("BOOSTBACK");
				}
			}
			break;
		}
		case Boostback:
		{
			b.phase = "BOOSTBACK";
			if (predictTimer <= 0) { Predict(w, b); predictTimer = 0.25; }
			const V3 miss = MissVectorEci(w, b, lastImpact, target);
			const double missLen = SurfaceDistance(lastImpact, target);
			if (miss.Len() > 1) boostDir = (miss.Norm() + up * 0.08).Norm();
			b.att = SlewDir(b.att, boostDir, 0.2 * dt);
			b.thrustDir = b.att;
			b.enginesOn = 3;
			b.throttle = missLen < 8000 ? 0.45 : 1.0;
			bestMiss = (std::min)(bestMiss, missLen);
			const bool overshoot = missLen > bestMiss + 300 && bestMiss < 15000;
			if (missLen < 400 || overshoot || b.prop < 14000)
			{
				b.enginesOn = 0;
				phase = Coast;
				phaseT = 0;
				char buf[96];
				std::snprintf(buf, sizeof buf, "Booster: boostback shutdown, predicted miss %.2f km", missLen / 1000);
				w.Log(buf, b.id);
			}
			break;
		}
		case Coast:
		{
			b.phase = "COAST";
			b.enginesOn = 0;
			b.att = SlewDir(b.att, (-vAir).Norm(), 0.12 * dt);
			GridFinSteer(w, b, dt);
			if (h < 62000 && Dot(vAir, up) < 0 && speed > 950)
			{
				phase = EntryBurn;
				phaseT = 0;
				entryStartSpeed = speed;
				w.Log("Booster: entry burn startup", b.id);
				w.Mark("ENTRY BURN");
			}
			else if (h < 40000 && Dot(vAir, up) < 0)
			{
				phase = Aero;
				phaseT = 0;
			}
			break;
		}
		case EntryBurn:
		{
			b.phase = "ENTRY BURN";
			b.att = SlewDir(b.att, (-vAir).Norm(), 0.3 * dt);
			b.thrustDir = b.att;
			b.enginesOn = 3;
			b.throttle = 1;
			const double endSpeed = (std::max)(520.0, entryStartSpeed * 0.5);
			if (speed <= endSpeed || b.prop < 6500)
			{
				b.enginesOn = 0;
				phase = Aero;
				phaseT = 0;
				w.Log("Booster: entry burn shutdown", b.id);
			}
			break;
		}
		case Aero:
		{
			b.phase = "AERO GUIDANCE";
			b.enginesOn = 0;
			b.att = SlewDir(b.att, (-vAir).Norm(), 0.3 * dt);
			GridFinSteer(w, b, dt);
			if (Dot(vAir, up) < 0 && StopAltitude(w, b, 0.8) <= 40.0)
			{
				phase = LandingBurn;
				phaseT = 0;
				w.Log("Booster: landing burn startup", b.id);
				w.Mark("LANDING BURN");
			}
			break;
		}
		case LandingBurn:
		{
			b.phase = "LANDING BURN";
			b.liftAccel = V3();
			const double hg = h - GroundElevation(w, b);
			if (hg < 900 && !b.legs) { b.legs = true; w.Log("Booster: landing legs deployed", b.id); }
			const double g = kMu / Dot(b.r, b.r);
			const double vz = Dot(vAir, up); // negative descending
			const V3 targetEci = w.EcefToEci(target);
			const V3 dH = Reject(targetEci - b.r, up);
			const V3 vH = Reject(vAir, up);
			double aVert = (vz * vz - 2.25) / (2 * (std::max)(hg, 0.5)) + g;
			if (vz > -1.0) aVert = g * 0.9;
			const double tgoL = Clamp(2.0 * (std::max)(hg, 1.0) / (std::max)(-vz, 1.0), 1.5, 60.0);
			V3 aH = dH * (6.0 / (tgoL * tgoL)) - vH * (4.0 / tgoL);
			if (b.manual)
			{
				const Enu f = LocalFrame(b.r);
				aH = f.east * (w.input.steerX * 3.0) + f.north * (w.input.steerY * 3.0) - vH * 0.15;
			}
			const double aHMax = 0.45 * aVert;
			if (aH.Len() > aHMax) aH = aH.Norm() * aHMax;
			const V3 aCmd = up * aVert + aH;
			const double tMax = b.eng.thrustSL;
			double thr = aCmd.Len() * b.Mass() / tMax;
			if (b.manual) thr = w.input.throttle;
			b.enginesOn = 1;
			b.throttle = Clamp(thr, b.eng.minThrottle, 1.0);
			const V3 dir = aCmd.Norm();
			b.att = SlewDir(b.att, dir, 0.6 * dt);
			b.thrustDir = b.att;
			if (b.prop <= 0) { b.enginesOn = 0; }
			break;
		}
		case Done:
			b.enginesOn = 0;
			break;
		}
		if (phase != LandingBurn && phase != Aero && phase != Coast) b.liftAccel = V3();
	}

	/** Altitude (above ground) at which the booster would stop if it lit one engine now at the given throttle. */
	double StopAltitude(const World& w, const Body& b, double thr) const
	{
		const V3 up = b.r.Norm();
		const V3 vAir = w.AirVelocity(b);
		double vz = -Dot(vAir, up);              // downward positive
		double vh = Reject(vAir, up).Len();
		double hh = b.Altitude() - GroundElevation(w, b);
		double m = b.Mass();
		const double g = kMu / Dot(b.r, b.r);
		const double dt = 0.1;
		for (int i = 0; i < 2000 && hh > -50; ++i)
		{
			const double rho = Density(hh);
			const double sp = std::sqrt(vz * vz + vh * vh);
			const double tt = b.eng.thrustSL * thr;
			const double drag = 0.5 * rho * sp * b.cdA / m;
			const double az = g - tt / m * (sp > 1 ? vz / sp : 1) - drag * vz;
			vh -= (tt / m * (sp > 1 ? vh / sp : 0) + drag * vh) * dt;
			if (vh < 0) vh = 0;
			vz += az * dt;
			m -= tt / (b.eng.ispSL * kG0) * dt;
			hh -= vz * dt;
			if (vz <= 0) return hh;
		}
		return -100;
	}

	void GridFinSteer(World& w, Body& b, double dt)
	{
		(void)dt;
		if (predictTimer <= 0) { Predict(w, b); predictTimer = 0.5; }
		const double rho = Density(b.Altitude());
		const V3 vAir = w.AirVelocity(b);
		const double q = 0.5 * rho * Dot(vAir, vAir);
		const V3 miss = MissVectorEci(w, b, lastImpact, target);
		const double aMax = (std::min)(6.0, q * b.cdA * 0.35 / b.Mass());
		const double mag = (std::min)(aMax, miss.Len() * 0.004);
		b.liftAccel = miss.Len() > 1 ? miss.Norm() * mag : V3();
	}

	double GroundElevation(const World&, const Body&) const override { return ship ? 2.0 : 0.0; }

	void OnGround(World& w, Body& b) override
	{
		const V3 vAir = w.AirVelocity(b);
		const V3 up = b.r.Norm();
		const double vz = -Dot(vAir, up);
		const double vh = Reject(vAir, up).Len();
		const V3 posEcef = w.EciToEcef(b.r);
		const double miss = SurfaceDistance(posEcef, target);
		b.touchdownSink = vz;
		b.touchdownHoriz = vh;
		b.touchdownMiss = miss;
		b.enginesOn = 0;
		b.liftAccel = V3();
		double lat, lon, alt;
		EcefToLatLon(posEcef, lat, lon, alt);
		b.padEcef = LatLonToEcef(lat, lon, GroundElevation(w, b));
		phase = Done;
		char buf[200];
		if (vz < 8.0 && vh < 4.0 && miss < padRadius && b.legs)
		{
			b.state = State::Landed;
			std::snprintf(buf, sizeof buf, "%s HAS LANDED on %s - %.1f m from centre, %.1f m/s", b.name == "Booster" ? "THE BOOSTER" : b.name.c_str(), targetName.empty() ? w.boosterTargetName.c_str() : targetName.c_str(), miss, vz);
			w.Log(buf, b.id);
			w.Mark("LANDING");
		}
		else
		{
			b.state = (ship && miss > padRadius) ? State::Splashed : State::Crashed;
			std::snprintf(buf, sizeof buf, "Booster lost (RUD) - %.1f m/s vertical, %.1f m/s lateral, %.0f m from target%s", vz, vh, miss, b.legs ? "" : ", legs stowed");
			w.Log(buf, b.id);
		}
	}
};

class Stage2Ctrl : public Controller
{
public:
	V3 planeN;
	double targetAlt = 300000;
	double sepT = 0;
	bool ignited = false, fairingSep = false, seco = false, deployed = false, deorbit = false;
	bool starlink = true;
	bool hasFairing = true;
	double secoT = 0, deployT = 0;
	double payloadMass = 0;

	void Update(World& w, Body& b, double dt) override
	{
		(void)dt;
		const double h = b.Altitude();
		if (!ignited)
		{
			b.phase = "COAST";
			b.enginesOn = 0;
			if (w.t - sepT > 7)
			{
				ignited = true;
				b.enginesOn = 1;
				b.throttle = 1;
				w.Log("Second stage engine ignition (SES-1)", b.id);
				w.Mark("SES-1");
			}
			return;
		}
		if (!seco)
		{
			b.phase = "SES-1 BURN";
			b.enginesOn = 1;
			b.throttle = 1;
			const V3 dir = InsertionSteer(w, b, planeN, targetAlt, ThrustAccelOf(b));
			b.att = SlewDir(b.att, dir, 0.08 * dt);
			b.thrustDir = b.att;
			if (hasFairing && !fairingSep && h > 110000)
			{
				fairingSep = true;
				b.dryMass -= Data::kFairing;
				b.attach &= ~Body::AttFairing;
				for (int i = 0; i < 2; ++i)
				{
					Body* f = w.Spawn(i == 0 ? "Fairing half A" : "Fairing half B", Kind::Fairing);
					const V3 side = Cross(b.att, b.r.Norm()).Norm() * (i == 0 ? 1.0 : -1.0);
					f->r = b.r + b.att * 12 + side * 3;
					f->v = b.v + side * 3;
					f->att = (b.att + side * 0.3).Norm();
					f->dryMass = Data::kFairing / 2;
					f->cdA = 18;
					f->roll = i * kPi;
					auto c = std::make_unique<DebrisCtrl>();
					c->chuteAlt = 9000; c->chuteCdA = 400; c->spin = 0.3;
					f->ctrl = std::move(c);
				}
				w.Log("Fairing separation", b.id);
				w.Mark("FAIRING");
			}
			const OrbitElems o = ComputeOrbit(b.r, b.v);
			if ((o.peri >= targetAlt - 12000 && h > 140000) || b.prop <= 0)
			{
				seco = true;
				secoT = w.t;
				b.enginesOn = 0;
				char buf[128];
				std::snprintf(buf, sizeof buf, "SECO-1: orbit %.0f x %.0f km, %.2f deg", o.peri / 1000, o.apo / 1000, o.inc);
				w.Log(buf, b.id);
				w.Mark("SECO-1");
			}
			return;
		}
		b.enginesOn = 0;
		if (!deployed)
		{
			b.phase = "ORBIT COAST";
			b.att = SlewDir(b.att, b.v.Norm(), 0.05 * dt);
			if (w.t - secoT > 90)
			{
				deployed = true;
				deployT = w.t;
				b.dryMass -= payloadMass;
				b.attach &= ~(Body::AttStarlink | Body::AttCapsule);
				Body* p = w.Spawn(starlink ? "Starlink stack" : "Cargo capsule", starlink ? Kind::Payload : Kind::Capsule);
				p->r = b.r + b.att * 9;
				p->v = b.v + b.att * 0.35;
				p->att = b.att;
				p->dryMass = payloadMass;
				p->cdA = 10;
				if (!starlink)
				{
					p->eng = Data::Draco();
					p->prop = 1400;
					p->dryMass = payloadMass - 1400;
					p->ctrl = std::make_unique<CapsuleCtrl>();
				}
				else
				{
					auto c = std::make_unique<DebrisCtrl>();
					p->ctrl = std::move(c);
				}
				w.Log(starlink ? "Payload deploy: Starlink satellites released" : "Capsule separation - beginning ISS rendezvous", b.id);
				w.Mark("DEPLOY");
			}
			return;
		}
		if (!deorbit)
		{
			b.phase = "PAYLOAD DEPLOYED";
			if (w.t - deployT > 1500)
			{
				const V3 retro = (-b.v).Norm();
				BurnHelper::Fire(b, retro, 1, 0.5);
				if (ComputeOrbit(b.r, b.v).peri < 0)
				{
					deorbit = true;
					BurnHelper::Cut(b);
					w.Log("Second stage deorbit burn complete", b.id);
					auto c = std::make_unique<DebrisCtrl>();
					c->breakupAlt = 70000;
					std::unique_ptr<Controller> nc(c.release());
					b.ctrl.swap(nc); // the running controller is kept alive until the end of the step
					w.graveyard.push_back(std::move(nc));
					return;
				}
			}
		}
	}
};

static bool LaunchAzimuthIsWest(const Body& b)
{
	double lat, lon, alt;
	EcefToLatLon(b.launchEcef, lat, lon, alt);
	return lat > 30;
}

class FalconStackCtrl : public Controller
{
public:
	V3 planeN;
	double inc = 53, targetAlt = 300000, reserve = 0;
	bool southward = false;
	bool lifted = false, meco = false, maxQMarked = false;
	double mecoT = 0;
	double payloadMass = Data::kStarlinkStack;
	bool starlink = true;
	bool targetIss = false;
	double prevQ = 0;
	// Falcon Heavy side boosters (modelled as strap-ons until separation)
	bool heavy = false, sidesSep = false;
	double sideProp = 0, sideReserve = 0;

	void Update(World& w, Body& b, double dt) override
	{
		const double met = w.Met();
		if (b.state == State::Pad)
		{
			b.phase = met < -3 ? "TERMINAL COUNT" : "IGNITION";
			b.enginesOn = met >= -3 ? 9 : 0;
			b.throttle = 1;
			b.att = b.r.Norm();
			b.thrustDir = b.att;
			if (met >= 0)
			{
				b.state = State::Flight;
				lifted = true;
				if (targetIss)
				{
					Body* iss = w.Find(w.issId);
					planeN = Cross(iss->r, iss->v).Norm();
				}
				else
				{
					double lat, lon, alt;
					EcefToLatLon(b.launchEcef, lat, lon, alt);
					planeN = PlaneNormalFromAzimuth(b.r, LaunchAzimuth(lat, inc, southward));
				}
				w.Log("LIFTOFF", b.id);
				w.Mark("LIFTOFF");
			}
			return;
		}
		if (!meco)
		{
			b.phase = "STAGE 1 ASCENT";
			const V3 up = b.r.Norm();
			const V3 vAir = w.AirVelocity(b);
			V3 dir;
			if (met < 9) dir = up;
			else if (met < 22) dir = InPlaneDir(up, planeN, (90.0 - (met - 9) / 13.0 * 7.5) * kDeg);
			else
			{
				V3 pv = Reject(vAir, planeN);
				dir = pv.Len() > 1 ? pv.Norm() : up;
				// do not pitch below 18 deg before MECO
				const double pitch = std::asin(Clamp(Dot(dir, up), -1.0, 1.0));
				if (pitch < 18 * kDeg) dir = InPlaneDir(up, planeN, 18 * kDeg);
			}
			b.att = SlewDir(b.att, dir, 0.1 * dt);
			b.thrustDir = b.att;
			b.enginesOn = 9;
			b.throttle = (met > 48 && met < 72) ? 0.78 : 1.0;
			if (heavy && !sidesSep)
			{
				// centre core throttles down to save propellant while the side boosters burn
				b.throttle = (met > 48 && met < 72) ? 0.6 : 0.68;
				const double pr = Clamp(Density(b.Altitude()) / 1.225, 0.0, 1.0);
				const EngineSpec m = Data::Merlin(9);
				const double thrust = 2 * m.count * Lerp(m.thrustVac, m.thrustSL, pr) * (met > 48 && met < 72 ? 0.8 : 1.0);
				const double isp = Lerp(m.ispVac, m.ispSL, pr);
				sideProp -= (std::min)(sideProp, thrust / (isp * kG0) * dt);
				b.extraThrust = thrust;
				b.extraMass = 2 * (Data::kS1Dry + 1200) + sideProp;
				if (sideProp <= 2 * sideReserve)
				{
					sidesSep = true;
					b.extraThrust = 0;
					b.extraMass = 0;
					b.attach &= ~Body::AttSideBoosters;
					const char* lzs[2] = {"LZ-1", "LZ-2"};
					for (int i = 0; i < 2; ++i)
					{
						Body* sb = w.Spawn(i == 0 ? "Side booster A" : "Side booster B", Kind::Booster);
						const V3 side = Cross(b.att, up).Norm() * (i == 0 ? 1.0 : -1.0);
						sb->r = b.r + side * 4.6;
						sb->v = b.v + side * 1.5;
						sb->att = b.att;
						sb->thrustDir = b.att;
						sb->dryMass = Data::kS1Dry + 1200;
						sb->prop = sideReserve;
						sb->eng = Data::Merlin(9);
						sb->cdA = 15;
						sb->launchEcef = b.launchEcef;
						sb->attach = Body::AttNosecone;
						auto bc = std::make_unique<BoosterCtrl>();
						const Site* lz = FindSite(b.launchEcef.Len() > 0 && LaunchAzimuthIsWest(b) ? "LZ-4" : lzs[i]);
						bc->target = LatLonToEcef(lz->lat, lz->lon, lz->elev);
						bc->targetName = lz->id;
						bc->padRadius = 45;
						sb->ctrl = std::move(bc);
					}
					w.Log("Side booster separation - BECO", b.id);
					w.Mark("BECO");
				}
			}
			if (!maxQMarked && b.q < prevQ && b.q > 15000) { maxQMarked = true; w.Mark("MAX-Q"); w.Log("Max-Q: peak aerodynamic pressure", b.id); }
			prevQ = b.q;
			if (b.prop <= reserve)
			{
				meco = true;
				mecoT = w.t;
				b.enginesOn = 0;
				w.Log("MECO - main engine cutoff", b.id);
				w.Mark("MECO");
			}
			return;
		}
		b.phase = "MECO";
		b.enginesOn = 0;
		if (w.t - mecoT >= 3)
		{
			// stage separation: this body becomes the booster, spawn the second stage
			Body* s2 = w.Spawn("Second stage", Kind::Stage2);
			s2->r = b.r + b.att * 14;
			s2->v = b.v + b.att * 1.2;
			s2->att = b.att;
			s2->thrustDir = b.att;
			s2->dryMass = Data::kS2Dry + payloadMass + (starlink ? Data::kFairing : 0);
			s2->prop = Data::kS2Prop;
			s2->eng = Data::MVac();
			s2->cdA = 6;
			s2->launchEcef = b.launchEcef;
			s2->trailEcef = b.trailEcef;
			s2->attach = b.attach & ~Body::AttStage2;
			b.attach = 0;
			auto c2 = std::make_unique<Stage2Ctrl>();
			c2->planeN = planeN;
			c2->targetAlt = targetAlt;
			c2->sepT = w.t;
			c2->starlink = starlink;
			c2->hasFairing = starlink;
			c2->payloadMass = payloadMass;
			s2->ctrl = std::move(c2);

			b.name = heavy ? "Center core" : "Booster";
			b.kind = Kind::Booster;
			b.dryMass = Data::kS1Dry;
			b.cdA = 15;
			auto bc = std::make_unique<BoosterCtrl>();
			bc->ship = w.boosterTargetIsShip;
			bc->padRadius = w.boosterTargetIsShip ? 32 : 45;
			if (w.boosterTargetIsShip)
			{
				// station the drone ship near the ballistic impact point, slightly up-range
				V3 imp;
				double ti;
				w.PredictImpact(b.r, b.v, b.cdA / b.Mass(), w.t, imp, ti, 3 * Data::Merlin(1).thrustSL / b.Mass());
				double lat, lon, alt, llat, llon, lalt;
				EcefToLatLon(imp, lat, lon, alt);
				EcefToLatLon(b.launchEcef, llat, llon, lalt);
				const double back = BearingDeg(imp, b.launchEcef);
				const double dr = SurfaceDistance(imp, b.launchEcef);
				double sl, so;
				Destination(lat, lon, back, dr * 0.10, sl, so);
				w.boosterTargetEcef = LatLonToEcef(sl, so, 0);
				char buf[160];
				std::snprintf(buf, sizeof buf, "%s on station %.0f km down-range", w.boosterTargetName.c_str(), SurfaceDistance(w.boosterTargetEcef, b.launchEcef) / 1000);
				w.Log(buf, -1);
			}
			bc->target = w.boosterTargetEcef;
			bc->targetName = w.boosterTargetName;
			w.Log("Stage separation confirmed", b.id);
			w.Mark("STAGE SEP");
			std::unique_ptr<Controller> nc(bc.release());
			b.ctrl.swap(nc);
			w.graveyard.push_back(std::move(nc));
		}
	}
};

// ----------------------------------------------------------------------------
// Space Shuttle
// ----------------------------------------------------------------------------
class OrbiterCtrl;

struct EntryGuidance
{
	// reference profile: range-to-go (km) -> altitude (km), speed (m/s)
	std::vector<std::pair<double, double>> hRef = {
		{0, 0}, {15, 4.6}, {40, 11.5}, {100, 26.5}, {200, 34}, {400, 41}, {800, 50}, {1500, 58},
		{3000, 67}, {5000, 73}, {7000, 82}, {8500, 122}, {30000, 130}};
	std::vector<std::pair<double, double>> vRef = {
		{0, 100}, {15, 150}, {40, 230}, {100, 760}, {200, 1250}, {400, 2000}, {800, 3300}, {1500, 4800},
		{3000, 6300}, {5000, 7200}, {7000, 7500}, {8500, 7650}, {30000, 7800}};
};

class OrbiterCtrl : public Controller
{
public:
	enum Phase { PostMeco, Oms2Wait, Oms2, Orbit, RendezvousP, Docked, DeorbitWait, DeorbitBurn, CoastToEI, Entry, Taem, Approach, Rollout, Stopped, Lost } phase = PostMeco;
	Rendezvous rv;
	bool rendezvous = true;
	const Site* runway = nullptr;
	double tig = 0;
	EntryGuidance ref;
	double phaseT = 0;
	bool gear = false, chuteOut = false;
	double touchdownT = 0;
	bool blackoutLogged = false;

	OrbiterCtrl() { rv.isShuttle = true; rv.engines = 2; rv.dockOffset = V3(25.2, -15.47, 0); } // ODS on IDA-2 (PMA-2), nose to zenith: matches the ISS model

	double GroundElevation(const World&, const Body&) const override { return runway ? runway->elev : 0.0; }

	// Runway geometry helpers (ECEF)
	V3 RunwayDir() const
	{
		const V3 c = LatLonToEcef(runway->lat, runway->lon, runway->elev);
		const Enu f = LocalFrame(c);
		const double a = runway->heading * kDeg;
		return (f.north * std::cos(a) + f.east * std::sin(a)).Norm();
	}
	V3 Touchdown() const
	{
		const V3 c = LatLonToEcef(runway->lat, runway->lon, runway->elev);
		return c - RunwayDir() * (runway->length / 2 - 700);
	}

	std::string Hint(const World& w, const Body& b) const override
	{
		if (phase != Approach || !runway) return {};
		const V3 p = w.EciToEcef(b.r);
		const V3 td = Touchdown();
		const V3 d = RunwayDir();
		const V3 up = td.Norm();
		const V3 rel = Reject(p - td, up);
		const double x = -Dot(rel, d);
		const double y = Dot(rel, Cross(up, d));
		const double hg = b.Altitude() - runway->elev;
		char buf[128];
		std::snprintf(buf, sizeof buf, "GLIDESLOPE %+5.0f m   CENTRELINE %+5.0f m", hg - ApproachAlt(x), y);
		return buf;
	}

	static double Hermite(double x0, double y0, double m0, double x1, double y1, double m1, double x)
	{
		const double hh = x1 - x0;
		const double t = (x - x0) / hh;
		const double t2 = t * t, t3 = t2 * t;
		return (2 * t3 - 3 * t2 + 1) * y0 + (t3 - 2 * t2 + t) * hh * m0 + (-2 * t3 + 3 * t2) * y1 + (t3 - t2) * hh * m1;
	}
	/** Reference height above runway as a function of distance x (m) before touchdown point. */
	static double ApproachAlt(double x)
	{
		// outer glideslope 19 deg -> pre-flare at ~690 m -> inner glideslope 1.5 deg -> touchdown
		const double tanOuter = std::tan(19.0 * kDeg), tanInner = std::tan(1.5 * kDeg);
		if (x >= 4800) return 690 + (x - 4800) * tanOuter;
		if (x <= 900) return (std::max)(0.0, x * tanInner);
		return Hermite(900, 900 * tanInner, tanInner, 4800, 690, tanOuter, x);
	}

	void PlanDeorbit(World& w, Body& b)
	{
		// propagate the orbit and find the next pass within cross-range of the runway
		const V3 site = LatLonToEcef(runway->lat, runway->lon, 0);
		V3 r = b.r, v = b.v;
		const double h = 10.0;
		double prevD = 1e12, prevPrevD = 1e12;
		double bestT = -1;
		for (double tt = 0; tt < 40 * 3600; tt += h)
		{
			const V3 a = r * (-kMu / std::pow(r.Len(), 3));
			v += a * h;
			r += v * h;
			const V3 g = w.EciToEcef(r, w.t + tt + h);
			const double d = SurfaceDistance(g, site);
			if (prevD < prevPrevD && prevD < d && prevD < 1100000 && tt > 4200)
			{
				bestT = w.t + tt;
				break;
			}
			prevPrevD = prevD;
			prevD = d;
		}
		if (bestT < 0) { w.Log("No landing opportunity found for " + runway->name, b.id); return; }
		tig = bestT - 3450;
		char buf[200];
		std::snprintf(buf, sizeof buf, "Deorbit planned to %s: TIG in %.0f min, cross-range %.0f km", runway->name.c_str(), (tig - w.t) / 60, prevD / 1000);
		w.Log(buf, b.id);
		phase = DeorbitWait;
	}

	void Update(World& w, Body& b, double dt) override
	{
		phaseT += dt;
		const V3 up = b.r.Norm();
		switch (phase)
		{
		case PostMeco:
			b.phase = "POST-MECO";
			b.att = SlewDir(b.att, b.v.Norm(), 0.03 * dt);
			if (phaseT > 30) { phase = Oms2Wait; phaseT = 0; }
			break;
		case Oms2Wait:
			b.phase = "COAST TO APOGEE";
			b.att = SlewDir(b.att, b.v.Norm(), 0.03 * dt);
			if (ComputeOrbit(b.r, b.v).apo - b.Altitude() < 2500 && phaseT > 60) { phase = Oms2; phaseT = 0; w.Log("OMS-2 burn: circularising", b.id); w.Mark("OMS-2"); }
			break;
		case Oms2:
		{
			b.phase = "OMS-2";
			BurnHelper::Fire(b, b.v.Norm(), 2);
			const OrbitElems o = ComputeOrbit(b.r, b.v);
			if (o.peri >= (std::min)(o.apo, b.Altitude()) - 12000 || b.prop <= 0)
			{
				BurnHelper::Cut(b);
				char buf[128];
				std::snprintf(buf, sizeof buf, "Orbit achieved: %.0f x %.0f km, %.2f deg", o.peri / 1000, o.apo / 1000, o.inc);
				w.Log(buf, b.id);
				w.Mark("ORBIT");
				phase = rendezvous ? RendezvousP : Orbit;
				phaseT = 0;
			}
			break;
		}
		case Orbit:
			b.phase = "ON ORBIT";
			BurnHelper::Cut(b);
			b.att = SlewDir(b.att, b.v.Norm(), 0.02 * dt);
			break;
		case RendezvousP:
			b.phase = rv.Name();
			if (rv.Update(w, b, dt)) { phase = Docked; phaseT = 0; }
			break;
		case Docked:
			b.phase = "DOCKED TO ISS";
			break;
		case DeorbitWait:
		{
			b.phase = "DEORBIT PREP";
			BurnHelper::Cut(b);
			const V3 retro = (-b.v).Norm();
			b.att = SlewDir(b.att, retro, 0.02 * dt);
			if (w.t >= tig) { phase = DeorbitBurn; phaseT = 0; w.Log("Deorbit burn ignition", b.id); w.Mark("DEORBIT"); }
			break;
		}
		case DeorbitBurn:
		{
			b.phase = "DEORBIT BURN";
			BurnHelper::Fire(b, (-b.v).Norm(), 2);
			if (ComputeOrbit(b.r, b.v).peri < 30000 || b.prop <= 0)
			{
				BurnHelper::Cut(b);
				phase = CoastToEI;
				phaseT = 0;
				w.Log("Deorbit burn complete - coasting to entry interface", b.id);
			}
			break;
		}
		case CoastToEI:
		{
			b.phase = "COAST TO EI";
			const V3 nose = SlewDir(w.AirVelocity(b).Norm(), up, 40 * kDeg);
			b.att = SlewDir(b.att, nose, 0.03 * dt);
			if (b.Altitude() < 122000) { phase = Entry; phaseT = 0; w.Log("Entry interface - 122 km", b.id); w.Mark("ENTRY"); }
			break;
		}
		case Entry:
		case Taem:
		case Approach:
			FlyAero(w, b, dt);
			break;
		case Rollout:
		{
			b.phase = "ROLLOUT";
			b.enginesOn = 0;
			b.liftAccel = V3();
			{
				// main gear on the ground: derotate until the nose gear touches down
				const V3 up = b.r.Norm();
				V3 level = Reject(b.att, up);
				if (level.Len() > 1e-6) b.att = SlewDir(b.att, level.Norm(), 3.0 * kDeg * dt);
			}
			const V3 vAir = w.AirVelocity(b);
			const double sp = vAir.Len();
			if (!chuteOut && sp < 95) { chuteOut = true; b.chute = true; w.Log("Drag chute deployed", b.id); }
			if (chuteOut && sp < 30) b.chute = false;
			if (sp < 0.5)
			{
				phase = Stopped;
				b.state = State::Stopped;
				b.padEcef = w.EciToEcef(b.r);
				w.Log("WHEELS STOP. Welcome home!", b.id);
				w.Mark("WHEELS STOP");
			}
			break;
		}
		case Stopped:
		case Lost:
			break;
		}
	}

	void FlyAero(World& w, Body& b, double dt)
	{
		const V3 vAir = w.AirVelocity(b);
		const double V = vAir.Len();
		const V3 vhat = vAir.Norm();
		const V3 up = b.r.Norm();
		const double h = b.Altitude();
		const double hg = h - runway->elev;
		const double mach = V / SpeedOfSound(h);
		const V3 pEcef = w.EciToEcef(b.r);
		const V3 td = Touchdown();
		const V3 rdir = RunwayDir();
		const V3 lineEntry = td - rdir * 15000.0;
		const double sTd = SurfaceDistance(pEcef, td);

		// Aim point: far away, home on the runway; close in, curve onto the extended centreline
		V3 aimEcef = td;
		double sRef = sTd;
		const double sLine = SurfaceDistance(pEcef, lineEntry);
		if (phase != Approach)
		{
			const double lead = Clamp(0.45 * sLine, 0.0, 30000.0);
			aimEcef = lineEntry - rdir * lead;
			// range along the curved path: to the lead point, then along the centreline, then the final 15 km
			sRef = SurfaceDistance(pEcef, aimEcef) + lead + 15000;
			if (phase == Entry && V < 900)
			{
				phase = Taem;
				w.Log("TAEM interface - Mach 2.5, heading alignment", b.id);
				w.Mark("TAEM");
			}
			if (phase == Taem)
			{
				const V3 rel = Reject(pEcef - td, td.Norm());
				const double along = -Dot(rel, rdir);
				const double cross = Dot(rel, Cross(td.Norm(), rdir));
				const V3 vEcef = RotZ(vAir, -w.Theta(w.t));
				const double hdgErr = std::acos(Clamp(Dot(Reject(vEcef, pEcef.Norm()).Norm(), rdir), -1.0, 1.0));
				if (along < 17000 && along > 4000 && std::fabs(cross) < 1500 && hdgErr < 25 * kDeg)
				{
					phase = Approach;
					w.Log("Final approach - outer glideslope 19 deg", b.id);
					w.Mark("FINAL");
				}
			}
		}
		else
		{
			// approach: aim ahead along centreline
			const V3 rel = Reject(pEcef - td, td.Norm());
			const double along = -Dot(rel, rdir);
			aimEcef = td - rdir * (std::max)(along - 2500.0, -3000.0);
			sRef = (std::max)(along, 0.0);
		}
		const double sKm = sRef / 1000;

		// references
		double gammaCmd, vRefNow;
		const double hErr = Interp(ref.hRef, sKm) * 1000 - h;
		if (phase == Approach)
		{
			const double x = sRef;
			const double hRefA = ApproachAlt(x) + runway->elev;
			const double slope = (ApproachAlt(x + 50) - ApproachAlt(x)) / 50;
			gammaCmd = -std::atan(slope) + Clamp((hRefA - h) * (x < 6000 ? 0.008 : 0.004), -0.2, 0.12);
			vRefNow = Lerp(105, 150, Clamp(x / 6000, 0.0, 1.0));
			const double hAgl = h - runway->elev;
			if (hAgl < 40) gammaCmd = (std::max)(gammaCmd, -std::asin(Clamp((1.2 + hAgl * 0.06) / (std::max)(V, 1.0), 0.0, 0.5)));
			if (b.manual)
			{
				const double gNow = std::asin(Clamp(Dot(vhat, up), -1.0, 1.0));
				gammaCmd = gNow + w.input.steerY * 4 * kDeg;
			}
		}
		else
		{
			const double s1 = Interp(ref.hRef, sKm + 5) - Interp(ref.hRef, (std::max)(sKm - 5, 0.0));
			const double gammaRef = -std::atan(s1 / (sKm + 5 - (std::max)(sKm - 5, 0.0)));
			const double k = V > 3000 ? 0.0002 : (V > 800 ? 0.0008 : 0.004);
			gammaCmd = gammaRef + Clamp(hErr * k * kDeg * 57.3 / 57.3, -0.25, 0.25);
			vRefNow = Interp(ref.vRef, sKm);
		}

		// heading to aim point
		const V3 aimEci = w.EcefToEci(aimEcef);
		V3 hdir = Reject(aimEci - b.r, up).Norm();
		if (b.manual && phase == Approach)
		{
			const V3 vh = Reject(vhat, up).Norm();
			const V3 right = Cross(vh, up);
			hdir = (vh + right * (w.input.steerX * 0.35)).Norm();
		}
		const V3 dDes = (hdir * std::cos(gammaCmd) + up * std::sin(gammaCmd)).Norm();

		// aerodynamics model
		const double cdA = mach > 5 ? 210 : (mach > 1.2 ? Lerp(75, 210, (mach - 1.2) / 3.8) : (mach > 0.9 ? 75 : 30));
		const double ld = mach > 4 ? 1.05 : (mach > 1.2 ? Lerp(2.0, 1.05, (mach - 1.2) / 2.8) : (mach > 0.9 ? 2.5 : 4.6));
		b.cdA = cdA;
		double ds = Clamp(1 + 2.0 * (V - vRefNow) / vRefNow, 0.55, phase == Approach ? 3.2 : 1.8);
		if (b.manual && phase == Approach) ds = w.input.speedbrake ? 2.6 : 1.0;
		b.dragScale = ds;
		b.speedbrake = mach < 1.0 && ds > 1.2;
		const double rho = Density(h);
		const double aD = 0.5 * rho * V * V * cdA * ds / b.Mass();
		const double tau = phase == Approach ? ((h - runway->elev) < 80 ? 1.0 : 2.0) : (V > 3000 ? 12.0 : 6.0);
		const V3 ePerp = Reject(dDes - vhat, vhat);
		const double rm = b.r.Len();
		const double g = kMu / (rm * rm);
		const double vh = Reject(vAir, up).Len();
		V3 aPerp = ePerp * (V / tau) + Reject(up * (g - vh * vh / rm), vhat);
		const double aLmax = aD / ds * ld * 1.2;
		if (aPerp.Len() > aLmax) aPerp = aPerp.Norm() * aLmax;
		b.liftAccel = aPerp;

		// attitude: angle of attack schedule and bank from lift direction
		const double alpha = (mach > 10 ? 40.0 : (mach > 2 ? Lerp(12, 40, (mach - 2) / 8) : (phase == Approach ? 7.0 : 10.0))) * kDeg;
		const V3 liftDir = aPerp.Len() > 1e-3 ? aPerp.Norm() : Reject(up, vhat).Norm();
		const V3 vertPerp = Reject(up, vhat).Norm();
		b.bank = std::atan2(Dot(Cross(vertPerp, liftDir), vhat), Dot(liftDir, vertPerp)) / kDeg;
		b.att = (vhat * std::cos(alpha) + liftDir * std::sin(alpha)).Norm();
		b.roll = 0;
		b.phase = phase == Entry ? "ENTRY" : (phase == Taem ? "TAEM" : "APPROACH & LANDING");
		if (!blackoutLogged && V > 6000 && h < 80000) { blackoutLogged = true; w.Log("Plasma blackout - peak heating", b.id); }
		if (!gear && phase == Approach && hg < 90) { gear = true; b.gearDown = true; w.Log("Gear down", b.id); }
		(void)dt;
	}

	void OnGround(World& w, Body& b) override
	{
		const V3 vAir = w.AirVelocity(b);
		const V3 up = b.r.Norm();
		const double vz = -Dot(vAir, up);
		const V3 pEcef = w.EciToEcef(b.r);
		const V3 td = Touchdown();
		const V3 rdir = RunwayDir();
		const V3 c = LatLonToEcef(runway->lat, runway->lon, runway->elev);
		const V3 rel = Reject(pEcef - c, c.Norm());
		const double along = Dot(rel, rdir);
		const double cross = Dot(rel, Cross(c.Norm(), rdir));
		const bool onRunway = phase == Approach && std::fabs(cross) < runway->width / 2 && std::fabs(along) < runway->length / 2;
		b.touchdownSink = vz;
		b.touchdownMiss = std::fabs(cross);
		b.touchdownHoriz = vAir.Len();
		char buf[200];
		(void)td;
		if (onRunway && vz < 6.0 && b.gearDown && vAir.Len() < 140)
		{
			phase = Rollout;
			b.state = State::Rollout;
			std::snprintf(buf, sizeof buf, "TOUCHDOWN at %.0f km/h, sink %.1f m/s, %.0f m off centreline", vAir.Len() * 3.6, vz, std::fabs(cross));
			w.Log(buf, b.id);
			w.Mark("TOUCHDOWN");
		}
		else
		{
			phase = Lost;
			b.state = State::Crashed;
			b.padEcef = pEcef;
			std::snprintf(buf, sizeof buf, "Orbiter lost: impact %.0f km/h, sink %.1f m/s%s", vAir.Len() * 3.6, vz, onRunway ? "" : " (off runway)");
			w.Log(buf, b.id);
		}
	}
};

class ShuttleStackCtrl : public Controller
{
public:
	V3 planeN;
	double srbProp = 2 * Data::kSrbProp;
	double srbBase = 0;
	bool srbSep = false, meco = false, maxQMarked = false, throttleUpLogged = false, rollLogged = false;
	double mecoT = 0, targetApo = 260000;
	double prevQ = 0;
	bool rendezvous = true;
	const Site* runway = nullptr;
	std::vector<std::pair<double, double>> srbProfile = {{0, 1.28}, {20, 1.25}, {50, 0.95}, {70, 1.0}, {100, 0.95}, {115, 0.6}, {124, 0.1}, {126, 0.0}};

	ShuttleStackCtrl()
	{
		double integral = 0;
		for (double t = 0; t < 126; t += 0.1) integral += Interp(srbProfile, t) * 0.1;
		srbBase = 2 * Data::kSrbProp / integral;
	}

	void Update(World& w, Body& b, double dt) override
	{
		const double met = w.Met();
		const V3 up = b.r.Norm();
		if (b.state == State::Pad)
		{
			b.phase = met < -6.6 ? "TERMINAL COUNT" : "MAIN ENGINE START";
			b.enginesOn = met >= -6.6 ? 3 : 0;
			b.throttle = met >= -6.6 ? Clamp((met + 6.6) / 3.0, 0.0, 1.0) : 0;
			b.att = up;
			b.thrustDir = up;
			if (met >= 0)
			{
				b.state = State::Flight;
				Body* iss = w.Find(w.issId);
				planeN = Cross(iss->r, iss->v).Norm();
				w.Log("SRB ignition - LIFTOFF", b.id);
				w.Mark("LIFTOFF");
			}
			return;
		}
		// SRBs
		if (!srbSep)
		{
			const double mdot = srbBase * Interp(srbProfile, met);
			const double pr = Clamp(Density(b.Altitude()) / 1.225, 0.0, 1.0);
			const double isp = Lerp(268, 242, pr);
			const double burn = (std::min)(srbProp, mdot * dt);
			srbProp -= burn;
			b.extraMass = 2 * Data::kSrbDry + srbProp;
			b.extraThrust = srbProp > 0 ? mdot * isp * kG0 : 0;
			if (met >= 125 || srbProp <= 0)
			{
				srbSep = true;
				b.attach &= ~Body::AttSrb;
				b.extraThrust = 0;
				b.extraMass = 0;
				for (int i = 0; i < 2; ++i)
				{
					Body* s = w.Spawn(i == 0 ? "Left SRB" : "Right SRB", Kind::SRB);
					const V3 side = Cross(b.att, up).Norm() * (i == 0 ? 1.0 : -1.0);
					s->r = b.r + side * 6;
					s->v = b.v + side * 4 - b.att * 3;
					s->att = b.att;
					s->dryMass = Data::kSrbDry + srbProp / 2;
					s->cdA = 12;
					s->launchEcef = b.launchEcef;
					auto c = std::make_unique<DebrisCtrl>();
					c->chuteAlt = 5000; c->chuteCdA = 2200; c->spin = 0.1;
					s->ctrl = std::move(c);
				}
				w.Log("SRB separation", b.id);
				w.Mark("SRB SEP");
			}
		}
		if (!meco)
		{
			b.phase = srbSep ? "SSME ASCENT" : "FIRST STAGE";
			// throttle bucket through Max-Q and 3 g limit later
			double thr = 1.0;
			if (met > 26 && met < 60) thr = 0.72;
			if (met >= 60 && !throttleUpLogged) { throttleUpLogged = true; w.Log("Go at throttle up", b.id); }
			if (srbSep)
			{
				const double pr = Clamp(Density(b.Altitude()) / 1.225, 0.0, 1.0);
				const double tFull = 3 * Lerp(b.eng.thrustVac, b.eng.thrustSL, pr);
				thr = (std::min)(1.0, 3.0 * kG0 * b.Mass() / tFull);
			}
			b.enginesOn = 3;
			b.throttle = (std::max)(thr, b.eng.minThrottle);
			if (!maxQMarked && b.q < prevQ && b.q > 15000) { maxQMarked = true; w.Mark("MAX-Q"); w.Log("Max-Q", b.id); }
			prevQ = b.q;
			// steering
			V3 dir;
			if (met < 7) dir = up;
			else if (!srbSep)
			{
				if (!rollLogged) { rollLogged = true; w.Log("Roll program - heads down", b.id); }
				if (met < 20) dir = InPlaneDir(up, planeN, (90.0 - (met - 7) / 13.0 * 6.5) * kDeg);
				else
				{
					const V3 pv = Reject(w.AirVelocity(b), planeN);
					dir = pv.Len() > 1 ? pv.Norm() : up;
				}
			}
			else dir = InsertionSteer(w, b, planeN, 112000, ThrustAccelOf(b));
			b.att = SlewDir(b.att, dir, 0.06 * dt);
			b.thrustDir = b.att;
			b.roll = Clamp((met - 7) / 13.0, 0.0, 1.0) * kPi; // heads-down
			const OrbitElems o = ComputeOrbit(b.r, b.v);
			if ((srbSep && o.apo >= targetApo && b.Altitude() > 100000) || b.prop <= 0)
			{
				meco = true;
				mecoT = w.t;
				b.enginesOn = 0;
				char buf[128];
				std::snprintf(buf, sizeof buf, "MECO: %.0f x %.0f km, %.0f t propellant left in ET", o.peri / 1000, o.apo / 1000, b.prop / 1000);
				w.Log(buf, b.id);
				w.Mark("MECO");
			}
			return;
		}
		b.phase = "MECO";
		b.enginesOn = 0;
		if (w.t - mecoT > 18)
		{
			Body* et = w.Spawn("External Tank", Kind::ExternalTank);
			const V3 down = -up;
			et->r = b.r + down * 9;
			et->v = b.v + down * 1.2;
			et->att = b.att;
			et->roll = b.roll;
			et->dryMass = Data::kEtDry + b.prop;
			et->cdA = 40;
			auto ec = std::make_unique<DebrisCtrl>();
			ec->breakupAlt = 70000;
			ec->spin = 0.05;
			et->ctrl = std::move(ec);

			b.attach = 0;
			b.name = "Orbiter";
			b.kind = Kind::Orbiter;
			b.dryMass = Data::kOrbiterDry + Data::kShuttlePayload;
			b.prop = Data::kOmsProp;
			b.eng = Data::Oms();
			b.cdA = 60;
			auto oc = std::make_unique<OrbiterCtrl>();
			oc->rendezvous = rendezvous;
			oc->runway = runway;
			w.Log("External Tank separation", b.id);
			w.Mark("ET SEP");
			std::unique_ptr<Controller> nc(oc.release());
			b.ctrl.swap(nc);
			w.graveyard.push_back(std::move(nc));
		}
	}
};

// ----------------------------------------------------------------------------
// World
// ----------------------------------------------------------------------------
World::World(const MissionConfig& c) : cfg(c)
{
	theta0 = Gmst(cfg.startUnixMs);
	launchT = cfg.countdown;
}

Body* World::Spawn(const std::string& name, Kind kind)
{
	auto b = std::make_unique<Body>();
	b->id = (int)bodies.size();
	b->name = name;
	b->kind = kind;
	b->spawnT = t;
	bodies.push_back(std::move(b));
	return bodies.back().get();
}

Body* World::Find(int id)
{
	if (id < 0 || id >= (int)bodies.size()) return nullptr;
	return bodies[id].get();
}

void World::Log(const std::string& text, int bodyId)
{
	log.push_back({Met(), text, bodyId});
}

void World::Mark(const std::string& name)
{
	for (auto& m : milestones)
		if (m.name == name && !m.done) { m.done = true; m.met = Met(); return; }
}

V3 World::Accel(const Body& b, const V3& r, const V3& v, double& outThrust, double& outMdot) const
{
	const double rm = r.Len();
	V3 a = r * (-kMu / (rm * rm * rm));
	const double h = rm - kRe;
	const double rho = Density(h);
	const double pr = Clamp(rho / 1.225, 0.0, 1.0);
	const double m = b.Mass();
	outThrust = 0;
	outMdot = 0;
	if (b.enginesOn > 0 && b.throttle > 0 && b.prop > 0)
	{
		const double ti = Lerp(b.eng.thrustVac, b.eng.thrustSL, pr);
		const double isp = Lerp(b.eng.ispVac, b.eng.ispSL, pr);
		const double tt = ti * b.enginesOn * b.throttle;
		outThrust = tt;
		outMdot = isp > 0 ? tt / (isp * kG0) : 0;
	}
	outThrust += b.extraThrust;
	a += b.thrustDir * (outThrust / m);
	if (rho > 0)
	{
		const V3 vAir = v - Cross(V3(0, 0, kOmega), r);
		const double vm = vAir.Len();
		a -= vAir * (0.5 * rho * vm * b.cdA * b.dragScale / m);
		a += b.liftAccel;
	}
	return a;
}

bool World::PredictImpact(const V3& r0, const V3& v0, double cdAOverM, double tStart, V3& outEcef, double& outT, double entryBurnAccel) const
{
	V3 r = r0, v = v0;
	double tt = tStart;
	bool burning = false, burned = false;
	double burnEnd = 0;
	for (int i = 0; i < 6000; ++i)
	{
		const double h = r.Len() - kRe;
		const double dt = h > 30000 ? 1.0 : 0.4;
		const double rm = r.Len();
		V3 a = r * (-kMu / (rm * rm * rm));
		const double rho = Density(h);
		if (rho > 0)
		{
			const V3 vAir = v - Cross(V3(0, 0, kOmega), r);
			a -= vAir * (0.5 * rho * vAir.Len() * cdAOverM);
			if (entryBurnAccel > 0)
			{
				const double sp = vAir.Len();
				if (!burned && !burning && h < 62000 && Dot(vAir, r) < 0 && sp > 950) { burning = true; burnEnd = (std::max)(520.0, sp * 0.5); }
				if (burning)
				{
					a -= vAir * (entryBurnAccel / sp);
					if (sp <= burnEnd) { burning = false; burned = true; }
				}
			}
		}
		v += a * (burning ? (std::min)(dt, 0.2) : dt);
		r += v * (burning ? (std::min)(dt, 0.2) : dt);
		tt += burning ? (std::min)(dt, 0.2) : dt;
		if (r.Len() - kRe <= 0)
		{
			outEcef = EciToEcef(r, tt);
			outT = tt;
			return true;
		}
	}
	outEcef = EciToEcef(r, tt);
	outT = tt;
	return false;
}

void World::Integrate(Body& b, double h)
{
	double thrust, mdot;
	const V3 a = Accel(b, b.r, b.v, thrust, mdot);
	const double rm = b.r.Len();
	const V3 grav = b.r * (-kMu / (rm * rm * rm));
	b.accel = (a - grav).Len() / kG0;
	b.v += a * h;
	b.r += b.v * h;
	if (mdot > 0)
	{
		b.prop -= mdot * h;
		if (b.prop <= 0) { b.prop = 0; }
	}
	const double hAlt = rm - kRe;
	const double rho = Density(hAlt);
	const V3 vAir = AirVelocity(b);
	b.q = 0.5 * rho * Dot(vAir, vAir);
	b.maxQ = (std::max)(b.maxQ, b.q);
	b.mach = vAir.Len() / SpeedOfSound(hAlt);
}

class DefaultCtrl : public Controller { public: void Update(World&, Body&, double) override {} };

void World::StepBody(Body& b, double h)
{
	if (b.state == State::Pad || b.state == State::Landed || b.state == State::Crashed || b.state == State::Splashed || b.state == State::Stopped)
	{
		b.r = EcefToEci(b.padEcef);
		b.v = Cross(V3(0, 0, kOmega), b.r);
		if (b.ctrl) b.ctrl->Update(*this, b, h);
		return;
	}
	if (b.state == State::Docked)
	{
		Body* iss = Find(b.dockedTo);
		if (iss)
		{
			b.r = Rendezvous::FromLvlh(*iss, b.padEcef);
			b.v = iss->v;
		}
		if (b.ctrl) b.ctrl->Update(*this, b, h);
		return;
	}
	if (b.ctrl) b.ctrl->Update(*this, b, h);
	if (b.state != State::Flight && b.state != State::Rollout) return;
	Integrate(b, h);
	if (b.state == State::Rollout)
	{
		// constrain to the runway surface and apply braking
		const double elev = b.ctrl ? b.ctrl->GroundElevation(*this, b) : 0.0;
		const V3 up = b.r.Norm();
		b.r = up * (kRe + elev);
		const V3 omegaR = Cross(V3(0, 0, kOmega), b.r);
		V3 vAir = Reject(b.v - omegaR, up);
		const double sp = vAir.Len();
		const double decel = (b.chute ? 1.3 : 0.0) + (sp < 70 ? 1.6 : 0.4);
		const double nsp = (std::max)(0.0, sp - decel * h);
		vAir = sp > 1e-6 ? vAir * (nsp / sp) : V3();
		b.v = vAir + omegaR;
		b.liftAccel = V3();
		return;
	}
	const double elev = b.ctrl ? b.ctrl->GroundElevation(*this, b) : 0.0;
	if (b.Altitude() <= elev && Dot(b.v - Cross(V3(0, 0, kOmega), b.r), b.r) < 0)
	{
		if (b.ctrl) b.ctrl->OnGround(*this, b);
		else DefaultCtrl().OnGround(*this, b);
	}
}


double World::SafeWarpLimit() const
{
	double lim = 100000;
	for (const auto& bp : bodies)
	{
		const Body& b = *bp;
		if (b.state == State::Pad && Met() > -60) lim = (std::min)(lim, 10.0);
		if (!b.Active()) continue;
		const bool debris = b.kind == Kind::Fairing || b.kind == Kind::SRB || b.kind == Kind::ExternalTank || b.kind == Kind::Payload || (b.kind == Kind::Stage2 && b.phase == "PAYLOAD DEPLOYED");
		if (debris) continue;
		if (b.Powered()) lim = (std::min)(lim, b.Altitude() < 140000 ? 10.0 : 50.0);
		else if (b.Altitude() < 140000) lim = (std::min)(lim, 10.0);
	}
	return lim;
}

void World::Step(double dt)
{
	double remaining = dt;
	while (remaining > 1e-9)
	{
		// choose global sub-step
		double h = 2.0;
		for (const auto& bp : bodies)
		{
			const Body& b = *bp;
			if (b.state == State::Pad && Met() > -10) h = (std::min)(h, 0.02);
			if (!b.Active()) continue;
			const double alt = b.Altitude();
			const bool debris = b.kind == Kind::Fairing || b.kind == Kind::SRB || b.kind == Kind::ExternalTank;
			if (debris && alt < 140000)
			{
				h = (std::min)(h, 0.1);
				continue;
			}
			if (b.Powered() || alt < 140000) h = (std::min)(h, 0.02);
			else if (b.state == State::Flight && b.ctrl) h = (std::min)(h, 0.5);
		}
		h = (std::min)(h, remaining);
		for (size_t bi = 0; bi < bodies.size(); ++bi) // bodies may be spawned during the loop
		{
			Body& b = *bodies[bi];
			StepBody(b, h);
			// telemetry trail
			b.trailTimer -= h;
			if (b.Active() && b.trailTimer <= 0)
			{
				b.trailTimer = b.Altitude() < 150000 ? 1.0 : 20.0;
				b.trailEcef.push_back(EciToEcef(b.r));
				if (b.trailEcef.size() > 6000) b.trailEcef.erase(b.trailEcef.begin(), b.trailEcef.begin() + 1000);
			}
			if (b.Active() && b.launchEcef.Len() > 0) b.downrange = SurfaceDistance(EciToEcef(b.r), b.launchEcef);
		}
		graveyard.clear();
		t += h;
		remaining -= h;
	}
}

void World::ToggleManual()
{
	Body* b = Focus();
	if (!b) return;
	b->manual = !b->manual;
	Log(std::string(b->manual ? "Manual control: " : "Autopilot: ") + b->name, b->id);
}

void World::CommandUndock()
{
	for (auto& bp : bodies)
	{
		Body& b = *bp;
		if (b.state == State::Docked && b.kind == Kind::Orbiter)
		{
			Body* iss = Find(b.dockedTo);
			b.state = State::Flight;
			V3 x, y, z;
			Rendezvous::Lvlh(*iss, x, y, z);
			b.v = iss->v + x * 0.4;
			b.dockedTo = -1;
			Log("Undocking - separation from ISS", b.id);
			Mark("UNDOCK");
		}
	}
}

void World::CommandDeorbit(const std::string& runwayId)
{
	const Site* rw = FindSite(runwayId);
	if (!rw) return;
	for (auto& bp : bodies)
	{
		Body& b = *bp;
		if (b.kind != Kind::Orbiter) continue;
		if (b.state == State::Docked) CommandUndock();
		auto* oc = dynamic_cast<OrbiterCtrl*>(b.ctrl.get());
		if (!oc) continue;
		if (oc->phase == OrbiterCtrl::Entry || oc->phase == OrbiterCtrl::Taem || oc->phase == OrbiterCtrl::Approach || oc->phase >= OrbiterCtrl::Rollout) return;
		oc->runway = rw;
		oc->PlanDeorbit(*this, b);
	}
}

// ----------------------------------------------------------------------------
// Mission factory
// ----------------------------------------------------------------------------
static void SetupIss(World& w, const V3& siteEcef, double phaseAheadDeg)
{
	Body* iss = w.Spawn("ISS", Kind::Station);
	w.issId = iss->id;
	iss->dryMass = 420000;
	iss->cdA = 0;
	const double rIss = kRe + kIssAlt;
	const double inc = kIssInc * kDeg;
	const V3 rs = w.EcefToEci(siteEcef, w.launchT);
	const double lat = std::asin(rs.z / rs.Len());
	const double lam = std::atan2(rs.y, rs.x);
	const double u = std::asin(Clamp(std::sin(lat) / std::sin(inc), -1.0, 1.0));
	const double dl = std::atan2(std::cos(inc) * std::sin(u), std::cos(u));
	const double raan = lam - dl;
	const double n = std::sqrt(kMu / (rIss * rIss * rIss));
	const double u0 = u + phaseAheadDeg * kDeg - n * w.launchT;
	auto pos = [&](double uu) {
		return V3(std::cos(raan) * std::cos(uu) - std::sin(raan) * std::sin(uu) * std::cos(inc),
		          std::sin(raan) * std::cos(uu) + std::cos(raan) * std::sin(uu) * std::cos(inc),
		          std::sin(uu) * std::sin(inc));
	};
	iss->r = pos(u0) * rIss;
	iss->v = (pos(u0 + 1e-6) - pos(u0)).Norm() * std::sqrt(kMu / rIss);
	iss->att = iss->v.Norm();
	iss->phase = "ORBIT";
}

std::unique_ptr<World> CreateMission(const MissionConfig& cfg)
{
	auto w = std::make_unique<World>(cfg);
	const Site* site = FindSite(cfg.launchSite);
	if (!site) site = &LaunchSites()[0];
	const V3 padEcef = LatLonToEcef(site->lat, site->lon, site->elev);
	const bool west = site->lat > 30;

	// ISS ahead by a phase that gives a short phasing period
	SetupIss(*w, LatLonToEcef(site->lat, site->lon, 0), cfg.type == MissionType::Shuttle ? 32.0 : 24.0);

	if (cfg.type == MissionType::Falcon)
	{
		for (const char* m : {"LIFTOFF", "MAX-Q", "MECO", "STAGE SEP", "SES-1", "FAIRING", "BOOSTBACK", "ENTRY BURN", "LANDING BURN", "LANDING", "SECO-1", "DEPLOY"})
			if (cfg.payloadStarlink || std::string(m) != "FAIRING") w->AddMilestone(m);
		const Site* lz = FindSite(cfg.landing);
		if (!lz || lz->westCoast != west) lz = FindSite(west ? "LZ-4" : "LZ-1");
		if (cfg.heavy && lz->type != Site::DroneShip) lz = FindSite(west ? "OCISLY" : "ASOG");
		if (cfg.heavy) w->AddMilestone("BECO");
		w->boosterTargetName = lz->id;
		w->boosterTargetIsShip = lz->type == Site::DroneShip;
		w->hasBoosterTarget = true;
		if (!w->boosterTargetIsShip) w->boosterTargetEcef = LatLonToEcef(lz->lat, lz->lon, lz->elev);

		Body* b = w->Spawn("Falcon", Kind::FalconStack);
		w->focusId = b->id;
		b->state = State::Pad;
		b->padEcef = padEcef;
		b->launchEcef = padEcef;
		b->r = w->EcefToEci(padEcef);
		// lighter manifests when the booster flies back to the launch site or for polar orbits
		double payload = cfg.payloadStarlink ? Data::kStarlinkStack : Data::kCargoCapsule;
		if (cfg.payloadStarlink && !w->boosterTargetIsShip) payload = west ? 7500 : 9500;
		else if (cfg.payloadStarlink && west) payload = 11500;
		b->dryMass = Data::kS1Dry + Data::kS2Dry + Data::kS2Prop + payload + (cfg.payloadStarlink ? Data::kFairing : 0);
		b->prop = Data::kS1Prop;
		b->eng = Data::Merlin(9);
		b->cdA = 5.5;
		b->attach = Body::AttStage2 | (cfg.payloadStarlink ? (Body::AttFairing | Body::AttStarlink) : Body::AttCapsule);
		auto c = std::make_unique<FalconStackCtrl>();
		if (cfg.heavy)
		{
			c->heavy = true;
			c->sideProp = 2 * Data::kS1Prop;
			c->sideReserve = 0.19 * Data::kS1Prop;
			b->attach |= Body::AttSideBoosters;
			b->extraMass = 2 * (Data::kS1Dry + 1200) + c->sideProp;
			b->cdA = 14;
		}
		c->starlink = cfg.payloadStarlink;
		c->payloadMass = payload;
		c->targetIss = !cfg.payloadStarlink;
		c->inc = cfg.payloadStarlink ? (west ? 97.6 : 53.0) : kIssInc;
		c->southward = west;
		c->targetAlt = cfg.payloadStarlink ? 240000 : 210000;
		c->reserve = w->boosterTargetIsShip ? 0.075 * Data::kS1Prop : 0.17 * Data::kS1Prop;
		if (cfg.heavy) c->reserve = 0.09 * Data::kS1Prop; // the centre core always flies to the drone ship
		b->ctrl = std::move(c);
		if (!cfg.payloadStarlink) w->AddMilestone("PROX OPS"), w->AddMilestone("DOCKING");
	}
	else
	{
		for (const char* m : {"LIFTOFF", "MAX-Q", "SRB SEP", "MECO", "ET SEP", "OMS-2", "ORBIT", "TI BURN", "PROX OPS", "DOCKING", "UNDOCK", "DEORBIT", "ENTRY", "TAEM", "FINAL", "TOUCHDOWN", "WHEELS STOP"})
			if (cfg.rendezvousISS || (std::string(m) != "TI BURN" && std::string(m) != "PROX OPS" && std::string(m) != "DOCKING" && std::string(m) != "UNDOCK")) w->AddMilestone(m);
		const Site* pad = FindSite("LC-39A");
		const V3 p39 = LatLonToEcef(pad->lat, pad->lon, 0);
		Body* b = w->Spawn("Space Shuttle", Kind::ShuttleStack);
		w->focusId = b->id;
		b->state = State::Pad;
		b->padEcef = p39;
		b->launchEcef = p39;
		b->r = w->EcefToEci(p39);
		b->dryMass = Data::kOrbiterDry + Data::kShuttlePayload + Data::kOmsProp + Data::kEtDry;
		b->prop = Data::kEtProp;
		b->extraMass = 2 * (Data::kSrbDry + Data::kSrbProp);
		b->eng = Data::Ssme();
		b->cdA = 28;
		b->attach = Body::AttSrb | Body::AttEt;
		auto c = std::make_unique<ShuttleStackCtrl>();
		c->rendezvous = cfg.rendezvousISS;
		c->runway = FindSite(cfg.runway);
		if (!c->runway) c->runway = FindSite("KSC-15");
		b->ctrl = std::move(c);
	}
	return w;
}
} // namespace Orb
