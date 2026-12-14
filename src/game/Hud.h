// Webcast-style telemetry overlay (Dear ImGui draw lists) plus menus.
#pragma once
#include "../sim/Sim.h"
#include <imgui.h>
#include <map>
#include <string>

struct HudState
{
	bool show = true;
	bool deorbitMenu = false;
	std::string cameraName;
	double warp = 1;
	bool paused = false;
	float exposure = 1;
	bool showHelp = false;
};

class Hud
{
public:
	void LoadFonts(const std::string& fontDir);
	/** Draws the flight overlay. Returns a runway id when the player picked one from the deorbit menu. */
	std::string Draw(Orb::World& w, HudState& s, float fps);
	/** Mission select screen. Returns true when the player pressed launch; fills cfg. */
	bool DrawMenu(Orb::MissionConfig& cfg, bool canResume, bool& resume, bool& quit);

	ImFont* small = nullptr;
	ImFont* medium = nullptr;
	ImFont* large = nullptr;
	ImFont* huge = nullptr;

private:
	void StageBlock(ImDrawList* dl, ImVec2 origin, const char* title, const Orb::World& w, const Orb::Body* b, bool alignRight);
	void Gauge(ImDrawList* dl, ImVec2 c, float radius, float frac, const char* value, const char* unit, const char* label);
	void PropBar(ImDrawList* dl, ImVec2 p, float width, const char* label, float frac, ImU32 col);
	void Timeline(ImDrawList* dl, const Orb::World& w, ImVec2 centre, float width);
	std::map<int, double> propMax_;
};
