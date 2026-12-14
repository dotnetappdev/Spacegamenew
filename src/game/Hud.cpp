#include "Hud.h"
#include "../engine/GL.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace Orb;

static const ImU32 kWhite = IM_COL32(255, 255, 255, 255);
static const ImU32 kDim = IM_COL32(255, 255, 255, 90);
static const ImU32 kShade = IM_COL32(0, 0, 0, 110);
static const ImU32 kAccent = IM_COL32(255, 255, 255, 230);
static const ImU32 kLox = IM_COL32(120, 200, 255, 255);
static const ImU32 kFuel = IM_COL32(255, 255, 255, 220);
static const ImU32 kWarn = IM_COL32(255, 170, 60, 255);

void Hud::LoadFonts(const std::string& dir)
{
	ImGuiIO& io = ImGui::GetIO();
	ImFontConfig cfg;
	cfg.OversampleH = 2;
	small = io.Fonts->AddFontFromFileTTF((dir + "/Rajdhani-SemiBold.ttf").c_str(), 17.0f, &cfg);
	if (!small) { small = io.Fonts->AddFontDefault(); medium = large = huge = small; return; }
	medium = io.Fonts->AddFontFromFileTTF((dir + "/Rajdhani-SemiBold.ttf").c_str(), 22.0f, &cfg);
	large = io.Fonts->AddFontFromFileTTF((dir + "/Rajdhani-Bold.ttf").c_str(), 34.0f, &cfg);
	huge = io.Fonts->AddFontFromFileTTF((dir + "/Rajdhani-Bold.ttf").c_str(), 52.0f, &cfg);
	io.FontDefault = small;
}

static void TextCentered(ImDrawList* dl, ImFont* f, float size, ImVec2 c, ImU32 col, const char* t)
{
	const ImVec2 sz = f->CalcTextSizeA(size, FLT_MAX, 0, t);
	dl->AddText(f, size, ImVec2(c.x - sz.x * 0.5f + 1, c.y - sz.y * 0.5f + 1), IM_COL32(0, 0, 0, 140), t);
	dl->AddText(f, size, ImVec2(c.x - sz.x * 0.5f, c.y - sz.y * 0.5f), col, t);
}

static void TextAt(ImDrawList* dl, ImFont* f, float size, ImVec2 p, ImU32 col, const char* t, bool right = false)
{
	if (right) p.x -= f->CalcTextSizeA(size, FLT_MAX, 0, t).x;
	dl->AddText(f, size, ImVec2(p.x + 1, p.y + 1), IM_COL32(0, 0, 0, 140), t);
	dl->AddText(f, size, p, col, t);
}

void Hud::Gauge(ImDrawList* dl, ImVec2 c, float r, float frac, const char* value, const char* unit, const char* label)
{
	const float a0 = 3.14159f * 0.75f, a1 = 3.14159f * 2.25f;
	dl->PathArcTo(c, r, a0, a1, 64);
	dl->PathStroke(kDim, 0, 3.0f);
	frac = std::clamp(frac, 0.0f, 1.0f);
	if (frac > 0.002f)
	{
		dl->PathArcTo(c, r, a0, a0 + (a1 - a0) * frac, 64);
		dl->PathStroke(kWhite, 0, 3.5f);
	}
	TextCentered(dl, large, 34, ImVec2(c.x, c.y - 4), kWhite, value);
	TextCentered(dl, small, 15, ImVec2(c.x, c.y + 22), kDim, unit);
	TextCentered(dl, small, 16, ImVec2(c.x, c.y + r * 0.95f), kAccent, label);
}

void Hud::PropBar(ImDrawList* dl, ImVec2 p, float width, const char* label, float frac, ImU32 col)
{
	TextAt(dl, small, 14, ImVec2(p.x, p.y - 2), kDim, label);
	const float x0 = p.x + 36;
	dl->AddRectFilled(ImVec2(x0, p.y + 5), ImVec2(p.x + width, p.y + 9), IM_COL32(255, 255, 255, 50), 2);
	dl->AddRectFilled(ImVec2(x0, p.y + 5), ImVec2(x0 + (p.x + width - x0) * std::clamp(frac, 0.0f, 1.0f), p.y + 9), col, 2);
}

void Hud::StageBlock(ImDrawList* dl, ImVec2 o, const char* title, const World& w, const Body* b, bool right)
{
	(void)right;
	const float r = 62;
	// soft backdrop
	dl->AddRectFilledMultiColor(ImVec2(o.x - 30, o.y - 40), ImVec2(o.x + 330, o.y + 150), IM_COL32(0, 0, 0, 0), IM_COL32(0, 0, 0, 0), kShade, kShade);
	TextAt(dl, medium, 20, ImVec2(o.x, o.y - 34), kWhite, title);
	char v[32];
	double speed = 0, alt = 0, propFrac = 0;
	std::string phase = "--";
	if (b)
	{
		speed = (b->state == State::Pad ? 0.0 : (b->Altitude() < 80000 ? w.AirVelocity(*b).Len() : b->v.Len())) * 3.6;
		alt = std::max(0.0, b->Altitude()) / 1000.0;
		double& pm = propMax_[b->id];
		pm = std::max(pm, b->prop);
		propFrac = pm > 0 ? b->prop / pm : 0;
		phase = b->phase.empty() ? StateName(b->state) : b->phase;
	}
	std::snprintf(v, sizeof v, b ? "%.0f" : "--", speed);
	Gauge(dl, ImVec2(o.x + 70, o.y + 60), r, (float)(speed / 28000.0), v, "KM/H", "SPEED");
	if (b) std::snprintf(v, sizeof v, alt < 10 ? "%.2f" : (alt < 100 ? "%.1f" : "%.0f"), alt);
	Gauge(dl, ImVec2(o.x + 215, o.y + 60), r, (float)(alt / 600.0), v, "KM", "ALTITUDE");
	if (b && b->kind == Kind::ShuttleStack)
	{
		PropBar(dl, ImVec2(o.x + 10, o.y + 128), 140, "LOX", (float)propFrac, kLox);
		PropBar(dl, ImVec2(o.x + 160, o.y + 128), 140, "LH2", (float)propFrac, kFuel);
	}
	else if (b && (b->kind == Kind::Orbiter || b->kind == Kind::Capsule))
		PropBar(dl, ImVec2(o.x + 10, o.y + 128), 290, b->kind == Kind::Orbiter ? "OMS" : "RCS", (float)propFrac, kFuel);
	else if (b && b->kind != Kind::Station)
	{
		PropBar(dl, ImVec2(o.x + 10, o.y + 128), 140, "LOX", (float)propFrac, kLox);
		PropBar(dl, ImVec2(o.x + 160, o.y + 128), 140, "RP-1", (float)propFrac, kFuel);
	}
	TextAt(dl, small, 15, ImVec2(o.x + 10, o.y + 142), kDim, phase.c_str());
}

void Hud::Timeline(ImDrawList* dl, const World& w, ImVec2 c, float width)
{
	const auto& ms = w.milestones;
	if (ms.empty()) return;
	int next = (int)ms.size();
	for (int i = 0; i < (int)ms.size(); ++i)
		if (!ms[i].done) { next = i; break; }
	const int show = 7;
	int first = std::clamp(next - 3, 0, std::max(0, (int)ms.size() - show));
	const int last = std::min((int)ms.size(), first + show);
	const float x0 = c.x - width / 2, x1 = c.x + width / 2;
	dl->AddLine(ImVec2(x0, c.y), ImVec2(x1, c.y), kDim, 2);
	const int n = last - first;
	for (int i = first; i < last; ++i)
	{
		const float x = n > 1 ? x0 + (x1 - x0) * (i - first) / (n - 1) : c.x;
		const bool done = ms[i].done;
		if (done) dl->AddCircleFilled(ImVec2(x, c.y), 6, kWhite);
		else dl->AddCircle(ImVec2(x, c.y), 6, kWhite, 0, 2);
		if (i == next) dl->AddCircle(ImVec2(x, c.y), 11, kAccent, 0, 1.5f);
		const bool up = ((i - first) & 1) == 0;
		char buf[96];
		if (done)
		{
			const int m = (int)(std::fabs(ms[i].met) / 60), s = (int)std::fabs(ms[i].met) % 60;
			std::snprintf(buf, sizeof buf, "%s  %02d:%02d", ms[i].name.c_str(), m, s);
		}
		else std::snprintf(buf, sizeof buf, "%s", ms[i].name.c_str());
		TextCentered(dl, small, 15, ImVec2(x, c.y + (up ? -20 : 20)), done ? kWhite : kDim, buf);
	}
}

std::string Hud::Draw(World& w, HudState& s, float fps)
{
	std::string picked;
	ImGuiIO& io = ImGui::GetIO();
	ImDrawList* dl = ImGui::GetBackgroundDrawList();
	const float W = io.DisplaySize.x, H = io.DisplaySize.y;
	if (!s.show) return picked;

	// Which bodies are "stage 1" and "stage 2" for the webcast blocks
	const Body *s1 = nullptr, *s2 = nullptr;
	const char *t1 = "STAGE 1", *t2 = "STAGE 2";
	if (w.cfg.type == MissionType::Falcon)
	{
		for (auto& b : w.bodies)
		{
			if (b->kind == Kind::FalconStack) s1 = s2 = b.get();
			if (b->kind == Kind::Booster) s1 = b.get();
			if (b->kind == Kind::Stage2) s2 = b.get();
		}
		const Body* cap = nullptr;
		for (auto& b : w.bodies) if (b->kind == Kind::Capsule) cap = b.get();
		if (cap && s2 && s2->state != State::Flight) { s2 = cap; t2 = "CAPSULE"; }
	}
	else
	{
		t1 = "SHUTTLE";
		t2 = "ORBITER";
		for (auto& b : w.bodies)
		{
			if (b->kind == Kind::ShuttleStack) s1 = s2 = b.get();
			if (b->kind == Kind::Orbiter) s1 = s2 = b.get();
		}
		t1 = "STACK";
		if (s1 && s1->kind == Kind::Orbiter) { s1 = nullptr; t1 = "ISS"; for (auto& b : w.bodies) if (b->kind == Kind::Station) s1 = b.get(); }
	}

	// bottom band
	dl->AddRectFilledMultiColor(ImVec2(0, H - 230), ImVec2(W, H), IM_COL32(0, 0, 0, 0), IM_COL32(0, 0, 0, 0), IM_COL32(0, 0, 0, 150), IM_COL32(0, 0, 0, 150));
	StageBlock(dl, ImVec2(40, H - 175), t1, w, s1, false);
	StageBlock(dl, ImVec2(W - 360, H - 175), t2, w, s2, true);

	// mission clock
	{
		const double met = w.Met();
		const double a = std::fabs(met);
		const int hh = (int)(a / 3600), mm = (int)std::fmod(a / 60, 60), ss = (int)std::fmod(a, 60);
		char buf[64];
		std::snprintf(buf, sizeof buf, "T%c %02d:%02d:%02d", met < 0 ? '-' : '+', hh, mm, ss);
		TextCentered(dl, huge, 52, ImVec2(W / 2, H - 52), kWhite, buf);
		const char* mission = w.cfg.type == MissionType::Falcon ? (w.cfg.payloadStarlink ? "STARLINK MISSION" : "ISS CARGO MISSION") : (w.cfg.rendezvousISS ? "SHUTTLE ISS ASSEMBLY FLIGHT" : "SHUTTLE ORBITAL FLIGHT");
		TextCentered(dl, small, 16, ImVec2(W / 2, H - 92), kDim, mission);
		if (W - 820.0f > 240.0f) Timeline(dl, w, ImVec2(W / 2, H - 140), std::min(W - 820.0f, 640.0f));
	}

	// event log (top left)
	{
		float y = 18;
		const int n = (int)w.log.size();
		for (int i = std::max(0, n - 7); i < n; ++i)
		{
			const auto& e = w.log[i];
			const double a = std::fabs(e.met);
			char buf[256];
			std::snprintf(buf, sizeof buf, "T%c%02d:%02d  %s", e.met < 0 ? '-' : '+', (int)(a / 60), (int)a % 60, e.text.c_str());
			const float age = (float)(n - 1 - i);
			TextAt(dl, small, 17, ImVec2(20, y), IM_COL32(255, 255, 255, (int)(255 - age * 25)), buf);
			y += 21;
		}
	}

	// top right status
	{
		char buf[160];
		const Body* f = w.Find(w.focusId);
		std::snprintf(buf, sizeof buf, "%s%s   WARP %gx   CAM %s", s.paused ? "PAUSED   " : "", f ? f->name.c_str() : "-", s.warp, s.cameraName.c_str());
		TextAt(dl, medium, 20, ImVec2(W - 20, 16), kWhite, buf, true);
		if (f)
		{
			const OrbitElems o = ComputeOrbit(f->r, f->v);
			if (f->Altitude() > 70000 && o.bound)
			{
				std::snprintf(buf, sizeof buf, "APOGEE %.0f KM   PERIGEE %.0f KM   INC %.1f°", o.apo / 1000, o.peri / 1000, o.inc);
				TextAt(dl, small, 17, ImVec2(W - 20, 42), kDim, buf, true);
			}
			else if (f->Active())
			{
				std::snprintf(buf, sizeof buf, "MACH %.1f   Q %.1f KPA   %.1f G", f->mach, f->q / 1000, f->accel / kG0);
				TextAt(dl, small, 17, ImVec2(W - 20, 42), kDim, buf, true);
			}
			if (f->manual)
			{
				TextAt(dl, medium, 20, ImVec2(W - 20, 66), kWarn, "MANUAL CONTROL", true);
				if (f->ctrl)
				{
					const std::string h = f->ctrl->Hint(w, *f);
					if (!h.empty()) TextAt(dl, medium, 20, ImVec2(W - 20, 90), kWarn, h.c_str(), true);
				}
			}
		}
		if (w.hasBoosterTarget && w.Met() > 0)
		{
			std::snprintf(buf, sizeof buf, "RECOVERY: %s", w.boosterTargetName.c_str());
			TextAt(dl, small, 17, ImVec2(W - 20, 116), kDim, buf, true);
		}
		std::snprintf(buf, sizeof buf, "%.0f FPS   F1 HELP", fps);
		TextAt(dl, small, 14, ImVec2(W - 20, H - 22), IM_COL32(255, 255, 255, 70), buf, true);
	}

	if (s.showHelp)
	{
		ImGui::SetNextWindowPos(ImVec2(W / 2, H / 2 - 60), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
		ImGui::SetNextWindowBgAlpha(0.75f);
		ImGui::Begin("Controls", &s.showHelp, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse);
		ImGui::TextUnformatted(
			"Mouse drag: orbit camera     Wheel: zoom\n"
			"V: camera mode (chase / ground / orbital / free)\n"
			"Tab: next vehicle     , / . : time warp     Space: pause\n"
			"M: manual control of focused vehicle\n"
			"  W/S throttle, arrows steer (pitch/yaw or bank), B speedbrake\n"
			"D: deorbit menu (orbiter)     U: undock from ISS\n"
			"O: orbits     L: Starlink     T: trails     C: clouds\n"
			"[ / ] exposure     H: hide HUD     F12: screenshot     Esc: menu");
		ImGui::End();
	}

	if (s.deorbitMenu)
	{
		ImGui::SetNextWindowPos(ImVec2(W / 2, H / 2 - 80), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
		ImGui::SetNextWindowBgAlpha(0.8f);
		ImGui::Begin("Deorbit - select runway", &s.deorbitMenu, ImGuiWindowFlags_AlwaysAutoResize);
		ImGui::PushFont(medium);
		for (const Site& r : Runways())
		{
			char label[128];
			std::snprintf(label, sizeof label, "%-8s  %s", r.id.c_str(), r.name.c_str());
			if (ImGui::Selectable(label)) { picked = r.id; s.deorbitMenu = false; }
		}
		ImGui::PopFont();
		ImGui::End();
	}
	return picked;
}

bool Hud::DrawMenu(MissionConfig& cfg, bool canResume, bool& resume, bool& quit)
{
	bool launch = false;
	ImGuiIO& io = ImGui::GetIO();
	const float W = io.DisplaySize.x, H = io.DisplaySize.y;
	ImDrawList* dl = ImGui::GetBackgroundDrawList();
	dl->AddRectFilledMultiColor(ImVec2(0, 0), ImVec2(W * 0.55f, H), IM_COL32(0, 0, 0, 200), IM_COL32(0, 0, 0, 0), IM_COL32(0, 0, 0, 0), IM_COL32(0, 0, 0, 200));
	TextAt(dl, huge, 64, ImVec2(70, 60), kWhite, "ORBITAL OPS");
	TextAt(dl, medium, 22, ImVec2(74, 122), kDim, "LAUNCH  /  RECOVERY  /  RENDEZVOUS");

	ImGui::SetNextWindowPos(ImVec2(70, 180));
	ImGui::SetNextWindowSize(ImVec2(460, 0));
	ImGui::SetNextWindowBgAlpha(0.0f);
	ImGui::Begin("##menu", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_AlwaysAutoResize);
	ImGui::PushFont(medium);
	int type = cfg.type == MissionType::Falcon ? 0 : 1;
	ImGui::TextDisabled("VEHICLE");
	ImGui::RadioButton("Falcon-class reusable booster", &type, 0);
	ImGui::RadioButton("Space Shuttle", &type, 1);
	cfg.type = type == 0 ? MissionType::Falcon : MissionType::Shuttle;
	ImGui::Spacing();
	auto combo = [](const char* label, std::string& value, const std::vector<const Site*>& opts) {
		std::string preview = value;
		if (const Site* s = FindSite(value)) preview = s->id + "  " + s->name;
		if (ImGui::BeginCombo(label, preview.c_str()))
		{
			for (const Site* s : opts)
			{
				const std::string l = s->id + "  " + s->name;
				if (ImGui::Selectable(l.c_str(), value == s->id)) value = s->id;
			}
			ImGui::EndCombo();
		}
	};
	if (cfg.type == MissionType::Falcon)
	{
		ImGui::TextDisabled("PAYLOAD");
		int pl = cfg.payloadStarlink ? 0 : 1;
		ImGui::RadioButton("Starlink batch", &pl, 0);
		ImGui::SameLine();
		ImGui::RadioButton("ISS cargo capsule", &pl, 1);
		cfg.payloadStarlink = pl == 0;
		if (!cfg.payloadStarlink) cfg.launchSite = "LC-39A";
		std::vector<const Site*> pads;
		for (const Site& s : LaunchSites()) if (cfg.payloadStarlink || !s.westCoast) pads.push_back(&s);
		ImGui::Spacing();
		ImGui::TextDisabled("LAUNCH SITE");
		combo("##pad", cfg.launchSite, pads);
		const Site* pad = FindSite(cfg.launchSite);
		const bool west = pad && pad->westCoast;
		std::vector<const Site*> lz;
		for (const Site& s : BoosterLandingSites()) if (s.westCoast == west) lz.push_back(&s);
		bool ok = false;
		for (auto* s : lz) ok |= s->id == cfg.landing;
		if (!ok && !lz.empty()) cfg.landing = lz[0]->id;
		ImGui::TextDisabled("BOOSTER RECOVERY");
		combo("##lz", cfg.landing, lz);
	}
	else
	{
		cfg.launchSite = "LC-39A";
		ImGui::TextDisabled("LAUNCH SITE");
		ImGui::TextUnformatted("LC-39A  Kennedy Space Center");
		ImGui::Checkbox("Rendezvous and dock with the ISS", &cfg.rendezvousISS);
		ImGui::TextDisabled("PLANNED LANDING");
		std::vector<const Site*> rw;
		for (const Site& s : Runways()) rw.push_back(&s);
		combo("##rw", cfg.runway, rw);
		const Site* r = FindSite(cfg.runway);
		if (r && r->tal) ImGui::TextColored(ImVec4(1, 0.7f, 0.3f, 1), "Transoceanic Abort Landing profile");
	}
	ImGui::Spacing();
	ImGui::Spacing();
	ImGui::PushFont(large);
	if (ImGui::Button("  LAUNCH  ")) launch = true;
	if (canResume) { ImGui::SameLine(); if (ImGui::Button("  RESUME  ")) resume = true; }
	ImGui::SameLine();
	if (ImGui::Button("  QUIT  ")) quit = true;
	ImGui::PopFont();
	ImGui::PopFont();
	ImGui::End();
	TextAt(dl, small, 15, ImVec2(70, H - 40), kDim, "Imagery: USGS (public domain), Sentinel-2 cloudless by EOX (CC BY 4.0), Solar System Scope (CC BY 4.0). Elevation: AWS Terrain Tiles.");
	return launch;
}
