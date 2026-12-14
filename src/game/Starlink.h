// Starlink-style constellation: Walker-delta shells propagated analytically (circular orbits).
#pragma once
#include "../sim/OrbCore.h"
#include <vector>

struct Shell
{
	double incDeg, altM;
	int planes, perPlane, phasing;
	const char* name;
};

class Starlink
{
public:
	Starlink();
	/** Positions (ECI, metres) at sim time t. */
	void Update(double t);
	const std::vector<Orb::V3>& Positions() const { return pos_; }
	const std::vector<Shell>& Shells() const { return shells_; }
	size_t Count() const { return pos_.size(); }
private:
	struct Sat { double raan, u0, n, r, inc; };
	std::vector<Shell> shells_;
	std::vector<Sat> sats_;
	std::vector<Orb::V3> pos_;
};
