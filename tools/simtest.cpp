// Headless mission test: flies each mission profile on autopilot and prints the event log.
#include "../src/sim/Sim.h"
#include <cstdio>
#include <cstring>
using namespace Orb;

static void PrintLog(World& w, size_t& shown)
{
	for (; shown < w.log.size(); ++shown)
	{
		const auto& e = w.log[shown];
		const int m = (int)(e.met < 0 ? -e.met : e.met);
		std::printf("  T%c%02d:%02d:%02d  %s\n", e.met < 0 ? '-' : '+', m / 3600, (m / 60) % 60, m % 60, e.text.c_str());
	}
}

static void Status(World& w, int id)
{
	Body* b = w.Find(id);
	if (!b) return;
	const OrbitElems o = ComputeOrbit(b->r, b->v);
	std::printf("    [%s] %s alt %.1f km v %.0f m/s prop %.1f t  orbit %.0fx%.0f  phase %s\n", b->name.c_str(), StateName(b->state), b->Altitude() / 1000, w.AirVelocity(*b).Len(), b->prop / 1000, o.peri / 1000, o.apo / 1000, b->phase.c_str());
}

static bool RunFalcon(const char* pad, const char* lz, bool starlink, bool heavy = false)
{
	MissionConfig c;
	c.type = MissionType::Falcon; c.launchSite = pad; c.landing = lz; c.payloadStarlink = starlink; c.heavy = heavy;
	c.startUnixMs = 1765750000000.0;
	auto w = CreateMission(c);
	std::printf("=== Falcon %s -> %s (%s)\n", pad, lz, starlink ? "Starlink" : "ISS cargo");
	size_t shown = 0;
	double nextStatus = 60;
	while (w->Met() < (starlink ? 1000 : 60000))
	{
		w->Step(w->SafeWarpLimit() > 20 ? 5.0 : 0.1);
		PrintLog(*w, shown);
		if (w->Met() > nextStatus && w->Met() < 700) { nextStatus += 60; for (auto& b : w->bodies) if (b->Active() && b->kind != Kind::Station && b->kind != Kind::Fairing) Status(*w, b->id); }
		bool docked = false;
		for (auto& b : w->bodies) if (b->state == State::Docked) docked = true;
		if (docked) break;
	}
	bool landed = true;
	int boosters = 0;
	for (auto& b : w->bodies) { if (b->kind == Kind::Booster) { ++boosters; landed = landed && b->state == State::Landed; Status(*w, b->id); } if (b->kind == Kind::Stage2 || b->kind == Kind::Capsule) Status(*w, b->id); }
	if (boosters == 0 || (heavy && boosters != 3)) landed = false;
	std::printf("  RESULT boosters %s\n\n", landed ? "LANDED" : "LOST");
	return landed;
}

static bool RunShuttle(const char* runway, bool iss)
{
	MissionConfig c;
	c.type = MissionType::Shuttle; c.launchSite = "LC-39A"; c.runway = runway; c.rendezvousISS = iss;
	c.startUnixMs = 1765750000000.0;
	auto w = CreateMission(c);
	std::printf("=== Shuttle -> %s %s\n", runway, iss ? "(ISS docking)" : "");
	size_t shown = 0;
	double nextStatus = 60;
	bool deorbitCmd = false;
	double dockT = -1;
	while (w->Met() < 4 * 86400)
	{
		w->Step(w->SafeWarpLimit() > 20 ? 5.0 : 0.1);
		PrintLog(*w, shown);
		if (w->Met() > nextStatus && w->Met() < 700) { nextStatus += 60; Status(*w, 1); }
		Body* o = w->Find(1);
		if (!deorbitCmd)
		{
			if (o->state == State::Docked && dockT < 0) dockT = w->Met();
			if ((iss && dockT > 0 && w->Met() > dockT + 3600) || (!iss && o->phase == "ON ORBIT"))
			{
				deorbitCmd = true;
				w->CommandDeorbit(runway);
			}
		}
		if (o->phase == "ENTRY" || o->phase == "TAEM" || o->phase == "APPROACH & LANDING")
		{
			static double nx = 0;
			if (w->Met() > nx) { nx = w->Met() + 120; Status(*w, 1); }
		}
		if (o->state == State::Stopped || o->state == State::Crashed) break;
	}
	Body* o = w->Find(1);
	Status(*w, 1);
	std::printf("  RESULT orbiter %s  (sink %.1f m/s, centreline %.0f m)\n\n", StateName(o->state), o->touchdownSink, o->touchdownMiss);
	return o->state == State::Stopped;
}

int main(int argc, char** argv)
{
	const char* only = argc > 1 ? argv[1] : "";
	int pass = 0, total = 0;
	auto run = [&](const char* tag, bool ok) { ++total; pass += ok; std::printf("%s: %s\n\n", tag, ok ? "PASS" : "FAIL"); };
	if (!*only || !std::strcmp(only, "falcon"))
	{
		run("F9 SLC-40 RTLS LZ-1 Starlink", RunFalcon("SLC-40", "LZ-1", true));
		run("F9 SLC-40 ASDS ASOG Starlink", RunFalcon("SLC-40", "ASOG", true));
		run("F9 SLC-4E RTLS LZ-4", RunFalcon("SLC-4E", "LZ-4", true));
		run("F9 SLC-4E ASDS OCISLY", RunFalcon("SLC-4E", "OCISLY", true));
		run("F9 LC-39A ISS cargo JRTI", RunFalcon("LC-39A", "JRTI", false));
		run("FH LC-39A Starlink, sides LZ-1/LZ-2, core ASOG", RunFalcon("LC-39A", "ASOG", true, true));
		run("FH SLC-40 Starlink", RunFalcon("SLC-40", "JRTI", true, true));
		run("FH LC-39A ISS cargo", RunFalcon("LC-39A", "ASOG", false, true));
	}
	if (!*only || !std::strcmp(only, "shuttle"))
	{
		run("Shuttle ISS -> KSC-15", RunShuttle("KSC-15", true));
		run("Shuttle -> KSC-33", RunShuttle("KSC-33", false));
		run("Shuttle -> EDW-22", RunShuttle("EDW-22", false));
		run("Shuttle -> WSSH-17", RunShuttle("WSSH-17", false));
		run("Shuttle -> TAL-ZZA", RunShuttle("TAL-ZZA", false));
	}
	std::printf("%d / %d passed\n", pass, total);
	return pass == total ? 0 : 1;
}
