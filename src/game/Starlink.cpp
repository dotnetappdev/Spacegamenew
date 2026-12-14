#include "Starlink.h"
#include <cmath>

using namespace Orb;

Starlink::Starlink()
{
	// Shell geometry from the public Gen1 / Gen2 filings
	shells_ = {
		{53.0, 550000, 72, 22, 17, "Shell 1 - 53.0 deg / 550 km"},
		{53.2, 540000, 72, 22, 39, "Shell 2 - 53.2 deg / 540 km"},
		{70.0, 570000, 36, 20, 11, "Shell 3 - 70 deg / 570 km"},
		{97.6, 560000, 6, 58, 1, "Shell 4 - 97.6 deg polar / 560 km"},
		{97.6, 560000, 4, 43, 1, "Shell 5 - 97.6 deg polar / 560 km"},
		{43.0, 530000, 28, 40, 7, "Gen2 - 43 deg / 530 km"},
	};
	for (const Shell& s : shells_)
	{
		const double r = kRe + s.altM;
		const double n = std::sqrt(kMu / (r * r * r));
		const int total = s.planes * s.perPlane;
		for (int p = 0; p < s.planes; ++p)
			for (int k = 0; k < s.perPlane; ++k)
			{
				Sat sat;
				sat.raan = 2 * kPi * p / s.planes;
				sat.u0 = 2 * kPi * k / s.perPlane + 2 * kPi * s.phasing * p / total;
				sat.n = n;
				sat.r = r;
				sat.inc = s.incDeg * kDeg;
				sats_.push_back(sat);
			}
	}
	pos_.resize(sats_.size());
}

void Starlink::Update(double t)
{
	for (size_t i = 0; i < sats_.size(); ++i)
	{
		const Sat& s = sats_[i];
		const double u = s.u0 + s.n * t;
		const double cu = std::cos(u), su = std::sin(u), cO = std::cos(s.raan), sO = std::sin(s.raan), ci = std::cos(s.inc), si = std::sin(s.inc);
		pos_[i] = V3(cO * cu - sO * su * ci, sO * cu + cO * su * ci, su * si) * s.r;
	}
}
