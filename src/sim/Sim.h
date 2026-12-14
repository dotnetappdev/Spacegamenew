// OrbitalOps flight simulation: bodies, physics integration and mission guidance.
#pragma once
#include "OrbCore.h"
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace Orb
{
class World;
struct Body;

enum class Kind { FalconStack, Booster, Stage2, Fairing, Payload, Capsule, ShuttleStack, Orbiter, SRB, ExternalTank, Station };
enum class State { Pad, Flight, Landed, Crashed, Splashed, Docked, Rollout, Stopped };

struct EngineSpec
{
	int count = 0;
	double thrustSL = 0, thrustVac = 0, ispSL = 0, ispVac = 0, minThrottle = 0.4;
};

class Controller
{
public:
	virtual ~Controller() = default;
	virtual void Update(World& w, Body& b, double dt) = 0;
	/** Called when the body reaches the ground/sea. Default: crash or splash. */
	virtual void OnGround(World& w, Body& b);
	/** Surface elevation (m) under this body for contact checks. */
	virtual double GroundElevation(const World&, const Body&) const { return 0.0; }
	/** Guidance hint shown to a player flying manually (e.g. suggested throttle). */
	virtual std::string Hint(const World&, const Body&) const { return {}; }
};

struct Body
{
	int id = 0;
	std::string name;
	Kind kind = Kind::FalconStack;
	State state = State::Flight;
	V3 r, v;                 // ECI position (m) and velocity (m/s)
	V3 padEcef;              // when on the pad / landed / docked offset
	double dryMass = 0, prop = 0;
	double extraMass = 0, extraThrust = 0, extraMdot = 0; // strap-ons (SRBs) still attached
	EngineSpec eng;
	int enginesOn = 0;
	double throttle = 0;
	V3 thrustDir{0, 0, 1};   // unit ECI
	V3 att{0, 0, 1};         // visual nose direction, unit ECI
	double roll = 0;         // visual roll about the nose (rad)
	double cdA = 5;          // drag area (m^2)
	double dragScale = 1;
	V3 liftAccel;            // extra aerodynamic acceleration set by guidance (m/s^2)
	bool legs = false, gridFins = false, chute = false, gearDown = false, speedbrake = false;
	double bank = 0;         // deg, for winged vehicles
	std::string phase;
	std::unique_ptr<Controller> ctrl;
	int dockedTo = -1;
	enum Attach { AttFairing = 1, AttStarlink = 2, AttCapsule = 4, AttSrb = 8, AttEt = 16, AttStage2 = 32, AttSideBoosters = 64, AttNosecone = 128 };
	int attach = 0;          // visual sub-assemblies still attached
	double spawnT = 0;       // sim time the body was created
	// telemetry
	double accel = 0, q = 0, mach = 0, maxQ = 0;
	double downrange = 0;
	V3 launchEcef;
	std::vector<V3> trailEcef;   // flown path in ECEF (m)
	double trailTimer = 0;
	double touchdownSink = 0, touchdownMiss = 0, touchdownHoriz = 0;
	bool manual = false;

	double Mass() const { return dryMass + prop + extraMass; }
	bool Powered() const { return (enginesOn > 0 && throttle > 0 && prop > 0) || extraThrust > 0; }
	bool Active() const { return state == State::Flight || state == State::Rollout; }
	double Altitude() const { return r.Len() - kRe; }
};

struct LogEvent { double met; std::string text; int bodyId; };
struct Milestone { std::string name; double met; bool done; };

struct PlayerInput
{
	double throttle = 0.6;  // manual throttle 0..1
	double steerX = 0, steerY = 0; // -1..1
	bool speedbrake = false;
};

enum class MissionType { Falcon, Shuttle };

struct MissionConfig
{
	MissionType type = MissionType::Falcon;
	std::string launchSite = "SLC-40";
	std::string landing = "LZ-1";        // booster landing (Falcon)
	std::string runway = "KSC-15";       // shuttle runway
	bool payloadStarlink = true;          // Falcon: Starlink batch vs ISS cargo capsule
	bool heavy = false;                   // Falcon Heavy: two side boosters that return to LZ-1 / LZ-2
	bool crewed = false;                  // crew capsule instead of cargo (same flight profile)
	std::string orbiterName = "Atlantis"; // Shuttle: which orbiter flies
	bool rendezvousISS = true;            // Shuttle: dock with ISS before landing
	double startUnixMs = 0;               // wall-clock epoch of T-countdown
	double countdown = 20;                // seconds before liftoff at sim start
};

class World
{
public:
	explicit World(const MissionConfig& cfg);

	MissionConfig cfg;
	double t = 0;          // sim seconds since start
	double launchT = 20;   // sim time of liftoff
	double theta0 = 0;
	PlayerInput input;
	std::vector<std::unique_ptr<Body>> bodies;
	std::vector<LogEvent> log;
	std::vector<Milestone> milestones;
	std::vector<std::unique_ptr<Controller>> graveyard; // controllers replaced mid-step
	int issId = -1;
	int focusId = 0;
	// recovery targets (ECEF)
	V3 boosterTargetEcef;
	bool hasBoosterTarget = false;
	bool boosterTargetIsShip = false;
	std::string boosterTargetName;
	double maxWarpAllowed = 1;

	double Met() const { return t - launchT; }
	double UnixMs() const { return cfg.startUnixMs + t * 1000.0; }
	double Theta(double tt) const { return theta0 + kOmega * tt; }
	V3 EcefToEci(const V3& p, double tt) const { return RotZ(p, Theta(tt)); }
	V3 EciToEcef(const V3& p, double tt) const { return RotZ(p, -Theta(tt)); }
	V3 EcefToEci(const V3& p) const { return EcefToEci(p, t); }
	V3 EciToEcef(const V3& p) const { return EciToEcef(p, t); }
	V3 AirVelocity(const Body& b) const { return b.v - Cross(V3(0, 0, kOmega), b.r); }

	Body* Spawn(const std::string& name, Kind kind);
	Body* Find(int id);
	Body* Focus() { return Find(focusId); }
	void Log(const std::string& text, int bodyId = -1);
	void Mark(const std::string& milestone);
	void AddMilestone(const std::string& name) { milestones.push_back({name, 0, false}); }

	/** Advance the simulation by dt seconds (internally sub-stepped). */
	void Step(double dt);
	/** Whether high time-warp is safe (nothing powered or in the atmosphere). */
	double SafeWarpLimit() const;

	// player commands
	void CommandDeorbit(const std::string& runwayId);
	void CommandUndock();
	void ToggleManual();

	// helpers shared by guidance
	V3 Accel(const Body& b, const V3& r, const V3& v, double& outThrust, double& outMdot) const;
	/** Predict ballistic impact point (ECEF) and time from a state. */
	/** entryBurnAccel > 0 also simulates a booster entry burn (retrograde, from 62 km down to half speed). */
	bool PredictImpact(const V3& r, const V3& v, double cdAOverM, double tStart, V3& outEcef, double& outT, double entryBurnAccel = 0) const;

private:
	void Integrate(Body& b, double h);
	void StepBody(Body& b, double dt);
};

std::unique_ptr<World> CreateMission(const MissionConfig& cfg);
const char* StateName(State s);
} // namespace Orb
