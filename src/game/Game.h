// Game: owns the simulation, camera, renderer and HUD; maps input to commands.
#pragma once
#include "Renderer.h"
#include "Hud.h"
#include <memory>

struct GLFWwindow;

enum class CamMode { Chase, Ground, Orbital, Free };

class Game
{
public:
	bool Init(GLFWwindow* win, int w, int h);
	void Start(const Orb::MissionConfig& cfg);
	/** One frame: input, simulation, rendering, HUD. */
	void Frame(double realDt, int fbW, int fbH);
	void OnKey(int key, int action, int mods);
	void OnScroll(double dy);
	bool WantsQuit() const { return quit_; }

	// screenshot / scripted helpers
	void FastForward(double met);
	void SetCamera(CamMode m, float yaw, float pitch, float dist);
	void SetFocusKind(Orb::Kind k);
	bool inMenu = true;
	HudState hud;
	RenderOptions opt;
	Renderer renderer;
	std::unique_ptr<Orb::World> world;

private:
	void UpdateCamera(double realDt);
	void HandleContinuousInput(double realDt);
	CameraState MakeCamera(int w, int h);
	Orb::V3 FocusEcef() const;
	void CycleFocus();
	void SetWarpIndex(int i);

	GLFWwindow* win_ = nullptr;
	Hud hudDraw_;
	Orb::MissionConfig cfg_;
	CamMode cam_ = CamMode::Chase;
	float yaw_ = 0.6f, pitch_ = 0.15f, dist_ = 120.0f;
	Orb::V3 freePos_;
	float freeYaw_ = 0, freePitch_ = 0;
	int warpIdx_ = 0;
	bool paused_ = false;
	bool quit_ = false;
	double realTime_ = 0;
	double lastMouseX_ = 0, lastMouseY_ = 0;
	bool dragging_ = false;
	float fps_ = 60;
	int lastFocus_ = -1;
	Orb::V3 groundCam_;
	Orb::V3 smoothFocus_;
	double dockMet_ = -1;
	bool autoDeorbitDone_ = false;
};
