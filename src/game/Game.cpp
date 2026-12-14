#include "Game.h"
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <algorithm>
#include <cmath>
#include <ctime>
#include <chrono>

using namespace Orb;

static const double kWarps[] = {1, 2, 5, 10, 25, 50, 100, 250, 1000, 5000};
static const int kNumWarps = sizeof(kWarps) / sizeof(kWarps[0]);

static Vec3 F(const V3& v) { return Vec3((float)v.x, (float)v.y, (float)v.z); }

bool Game::Init(GLFWwindow* win, int w, int h)
{
	win_ = win;
	if (!renderer.Init(w, h)) return false;
	hudDraw_.LoadFonts(AssetPath("assets/fonts"));
	cfg_.startUnixMs = (double)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
	// a pleasant default: the menu shows the Cape from low orbit
	Start(cfg_);
	inMenu = true;
	return true;
}

void Game::Start(const MissionConfig& cfg)
{
	cfg_ = cfg;
	if (cfg_.startUnixMs <= 0)
		cfg_.startUnixMs = (double)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
	world = CreateMission(cfg_);
	cam_ = CamMode::Chase;
	yaw_ = 0.6f;
	pitch_ = 0.12f;
	dist_ = cfg_.type == MissionType::Shuttle ? 140.0f : 160.0f;
	warpIdx_ = 0;
	paused_ = false;
	lastFocus_ = -1;
	inMenu = false;
	groundCam_ = V3();
	dockMet_ = -1;
	autoDeorbitDone_ = false;
}

void Game::FastForward(double met)
{
	while (world->Met() < met)
	{
		const double step = std::min(met - world->Met(), std::min(world->SafeWarpLimit() / 10.0 + 0.5, 20.0));
		world->Step(std::max(step, 0.02));
		if (world->cfg.type == MissionType::Shuttle && !autoDeorbitDone_)
			for (auto& b : world->bodies)
			{
				if (b->kind != Kind::Orbiter) continue;
				if (b->state == State::Docked && dockMet_ < 0) dockMet_ = world->Met();
				const bool due = world->cfg.rendezvousISS ? (dockMet_ > 0 && world->Met() > dockMet_ + 3600) : b->phase == "ON ORBIT";
				if (due) { world->CommandDeorbit(world->cfg.runway); autoDeorbitDone_ = true; }
			}
	}
}

void Game::SetCamera(CamMode m, float yaw, float pitch, float dist)
{
	cam_ = m;
	yaw_ = yaw;
	pitch_ = pitch;
	dist_ = dist;
	groundCam_ = V3();
}

void Game::SetFocusKind(Kind k)
{
	for (auto& b : world->bodies)
		if (b->kind == k) { world->focusId = b->id; return; }
}

V3 Game::FocusEcef() const
{
	const Body* b = world->Find(world->focusId);
	if (!b) return LatLonToEcef(28.5, -80.6, 0);
	return world->EciToEcef(b->r);
}

void Game::CycleFocus()
{
	auto& bs = world->bodies;
	if (bs.empty()) return;
	int idx = 0;
	for (int i = 0; i < (int)bs.size(); ++i)
		if (bs[i]->id == world->focusId) idx = i;
	for (int k = 1; k <= (int)bs.size(); ++k)
	{
		const Body& b = *bs[(idx + k) % bs.size()];
		if (b.kind == Kind::Fairing || b.kind == Kind::Payload) continue;
		world->focusId = b.id;
		break;
	}
}

void Game::SetWarpIndex(int i)
{
	warpIdx_ = std::clamp(i, 0, kNumWarps - 1);
}

void Game::OnScroll(double dy)
{
	if (ImGui::GetIO().WantCaptureMouse) return;
	dist_ = (float)std::clamp(dist_ * std::pow(0.88, dy), 8.0, 4.0e7);
}

void Game::OnKey(int key, int action, int mods)
{
	(void)mods;
	if (action != GLFW_PRESS) return;
	if (key == GLFW_KEY_ESCAPE) { inMenu = !inMenu; return; }
	if (inMenu || !world) return;
	World& w = *world;
	switch (key)
	{
	case GLFW_KEY_TAB: CycleFocus(); break;
	case GLFW_KEY_PERIOD: SetWarpIndex(warpIdx_ + 1); break;
	case GLFW_KEY_COMMA: SetWarpIndex(warpIdx_ - 1); break;
	case GLFW_KEY_SPACE: paused_ = !paused_; break;
	case GLFW_KEY_M: w.ToggleManual(); break;
	case GLFW_KEY_B: w.input.speedbrake = !w.input.speedbrake; break;
	case GLFW_KEY_V:
		cam_ = (CamMode)(((int)cam_ + 1) % 4);
		groundCam_ = V3();
		if (cam_ == CamMode::Free) { freePos_ = FocusEcef() + LocalFrame(FocusEcef()).up * 300.0; freeYaw_ = 0; freePitch_ = -0.3f; }
		if (cam_ == CamMode::Orbital) dist_ = std::max(dist_, 3.0e6f);
		if (cam_ == CamMode::Chase) dist_ = std::min(dist_, 2000.0f);
		break;
	case GLFW_KEY_O: opt.orbits = !opt.orbits; break;
	case GLFW_KEY_L: opt.starlink = !opt.starlink; break;
	case GLFW_KEY_T: opt.trails = !opt.trails; break;
	case GLFW_KEY_C: opt.clouds = !opt.clouds; break;
	case GLFW_KEY_H: hud.show = !hud.show; break;
	case GLFW_KEY_F1: hud.showHelp = !hud.showHelp; break;
	case GLFW_KEY_D: hud.deorbitMenu = !hud.deorbitMenu; break;
	case GLFW_KEY_U: w.CommandUndock(); break;
	case GLFW_KEY_LEFT_BRACKET: opt.exposure = std::max(0.1f, opt.exposure / 1.15f); break;
	case GLFW_KEY_RIGHT_BRACKET: opt.exposure = std::min(10.0f, opt.exposure * 1.15f); break;
	default: break;
	}
}

void Game::HandleContinuousInput(double dt)
{
	World& w = *world;
	auto down = [&](int k) { return glfwGetKey(win_, k) == GLFW_PRESS; };
	if (!ImGui::GetIO().WantCaptureKeyboard)
	{
		if (down(GLFW_KEY_W)) w.input.throttle = std::min(1.0, w.input.throttle + dt * 0.6);
		if (down(GLFW_KEY_S)) w.input.throttle = std::max(0.0, w.input.throttle - dt * 0.6);
		w.input.steerX = (down(GLFW_KEY_RIGHT) ? 1.0 : 0.0) - (down(GLFW_KEY_LEFT) ? 1.0 : 0.0);
		w.input.steerY = (down(GLFW_KEY_UP) ? 1.0 : 0.0) - (down(GLFW_KEY_DOWN) ? 1.0 : 0.0);
		if (cam_ == CamMode::Free)
		{
			const double sp = std::max(20.0, (freePos_.Len() - kRe) * 0.8) * dt * (down(GLFW_KEY_LEFT_SHIFT) ? 5.0 : 1.0);
			const Enu e = LocalFrame(freePos_);
			const V3 fwd = (e.north * std::cos(freeYaw_) + e.east * std::sin(freeYaw_));
			const V3 right = Cross(fwd, e.up);
			if (down(GLFW_KEY_I)) freePos_ = freePos_ + fwd * sp;
			if (down(GLFW_KEY_K)) freePos_ = freePos_ - fwd * sp;
			if (down(GLFW_KEY_J)) freePos_ = freePos_ - right * sp;
			if (down(GLFW_KEY_SEMICOLON)) freePos_ = freePos_ + right * sp;
			if (down(GLFW_KEY_R)) freePos_ = freePos_ + e.up * sp;
			if (down(GLFW_KEY_F)) freePos_ = freePos_ - e.up * sp;
		}
	}
	// mouse orbit
	double mx, my;
	glfwGetCursorPos(win_, &mx, &my);
	const bool lmb = glfwGetMouseButton(win_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS || glfwGetMouseButton(win_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
	if (lmb && !ImGui::GetIO().WantCaptureMouse)
	{
		if (dragging_)
		{
			const float dx = (float)(mx - lastMouseX_), dy = (float)(my - lastMouseY_);
			if (cam_ == CamMode::Free) { freeYaw_ += dx * 0.004f; freePitch_ = std::clamp(freePitch_ - dy * 0.004f, -1.5f, 1.5f); }
			else { yaw_ -= dx * 0.005f; pitch_ = std::clamp(pitch_ + dy * 0.005f, -1.5f, 1.5f); }
		}
		dragging_ = true;
	}
	else dragging_ = false;
	lastMouseX_ = mx;
	lastMouseY_ = my;
}

CameraState Game::MakeCamera(int w, int h)
{
	CameraState c;
	c.width = w;
	c.height = h;
	const V3 target = FocusEcef();
	const Enu e = LocalFrame(target);
	auto terrainFloor = [&](V3 p, double clearance) {
		double lat, lon, alt;
		EcefToLatLon(p, lat, lon, alt);
		const double g = std::max(0.0, renderer.GetTerrain().HeightAt(lat, lon)) + clearance;
		if (alt < g) p = p + p.Norm() * (g - alt);
		return p;
	};
	switch (cam_)
	{
	case CamMode::Chase:
	{
		// orbit around the vehicle in its local horizon frame
		const V3 off = (e.north * (std::cos(yaw_) * std::cos(pitch_)) + e.east * (std::sin(yaw_) * std::cos(pitch_)) + e.up * std::sin(pitch_)) * dist_;
		c.posEcef = terrainFloor(target + off, 2.0);
		const V3 f = (target - c.posEcef).Norm();
		c.fwd = F(f);
		c.up = F(e.up);
		c.fovY = 0.75f;
		break;
	}
	case CamMode::Ground:
	{
		// tracking camera near the closest site
		if (groundCam_.Len() < 1)
		{
			const Body* b = world->Find(world->focusId);
			V3 site = b ? b->launchEcef : V3();
			if (site.Len() < 1) site = b ? b->padEcef : V3();
			if (b && (b->kind == Kind::Booster) && world->hasBoosterTarget) site = world->boosterTargetEcef;
			if (b && b->kind == Kind::Orbiter && b->Altitude() < 120000)
			{
				double best = 1e30;
				for (const Site& r : Runways())
				{
					const V3 p = LatLonToEcef(r.lat, r.lon, r.elev);
					const double d = (p - target).Len();
					if (d < best) { best = d; site = p; }
				}
			}
			if (site.Len() < 1) site = target;
			const Enu se = LocalFrame(site);
			const double dkm = b && b->kind == Kind::Booster && world->boosterTargetIsShip ? 900.0 : 1800.0;
			groundCam_ = terrainFloor(site + se.north * (-dkm * 0.8) + se.east * (dkm * 0.6), 3.0);
		}
		c.posEcef = groundCam_;
		const V3 f = (target - c.posEcef).Norm();
		c.fwd = F(f);
		c.up = F(c.posEcef.Norm());
		// zoom with distance (long lens tracking)
		const double d = (target - c.posEcef).Len();
		// long-lens tracking: keep the vehicle (plus room for its plume) a good size in frame
		const Body* fb = world->Find(world->focusId);
		double size = 70.0;
		if (fb && (fb->kind == Kind::Orbiter || fb->kind == Kind::Booster)) size = 55.0;
		if (fb && fb->Powered()) size *= 2.5;
		c.fovY = (float)std::clamp(2.0 * std::atan(size / std::max(d, 1.0)), 0.004, 1.0);
		break;
	}
	case CamMode::Orbital:
	{
		const V3 up = target.Norm();
		V3 ref = Reject(V3(0, 0, 1), up);
		if (ref.Len() < 1e-3) ref = Reject(V3(1, 0, 0), up);
		ref = ref.Norm();
		const V3 side = Cross(up, ref);
		const V3 off = (ref * (std::cos(yaw_) * std::cos(pitch_)) + side * (std::sin(yaw_) * std::cos(pitch_)) + up * std::sin(pitch_ + 0.6f)) * std::max(dist_, 2.0e5f);
		c.posEcef = target + off;
		c.fwd = F((target - c.posEcef).Norm());
		c.up = F(up);
		c.fovY = 0.8f;
		break;
	}
	case CamMode::Free:
	{
		freePos_ = terrainFloor(freePos_, 2.0);
		const Enu fe = LocalFrame(freePos_);
		const V3 f = (fe.north * std::cos(freeYaw_) + fe.east * std::sin(freeYaw_)) * std::cos(freePitch_) + fe.up * std::sin(freePitch_);
		c.posEcef = freePos_;
		c.fwd = F(f);
		c.up = F(fe.up);
		c.fovY = 0.9f;
		break;
	}
	}
	// avoid degenerate up vectors
	if (std::fabs(Dot3(c.fwd.Norm(), c.up.Norm())) > 0.995f) c.up = F(e.north);
	return c;
}

void Game::Frame(double realDt, int fbW, int fbH)
{
	realTime_ += realDt;
	fps_ = fps_ * 0.95f + 0.05f * (float)(1.0 / std::max(realDt, 1e-4));
	double simDt = 0;
	if (world && !inMenu)
	{
		HandleContinuousInput(realDt);
		const double limit = std::min(world->SafeWarpLimit(), 5000.0);
		while (warpIdx_ > 0 && kWarps[warpIdx_] > limit) --warpIdx_;
		if (!paused_)
		{
			simDt = std::min(realDt, 0.1) * kWarps[warpIdx_];
			world->Step(simDt);
		}
		// Shuttle flight plan: one hour docked to the ISS (or reaching orbit without the ISS), then deorbit
		// to the planned runway. The player can pick another runway at any time with D.
		if (world->cfg.type == MissionType::Shuttle && !autoDeorbitDone_)
		{
			for (auto& b : world->bodies)
			{
				if (b->kind != Kind::Orbiter || b->manual) continue;
				if (b->state == State::Docked && dockMet_ < 0) dockMet_ = world->Met();
				const bool due = world->cfg.rendezvousISS ? (dockMet_ > 0 && world->Met() > dockMet_ + 3600) : b->phase == "ON ORBIT";
				if (due)
				{
					world->CommandDeorbit(world->cfg.runway);
					autoDeorbitDone_ = true;
				}
			}
		}
		if (hud.deorbitMenu) autoDeorbitDone_ = true;
		if (world->focusId != lastFocus_)
		{
			lastFocus_ = world->focusId;
			groundCam_ = V3();
		}
	}
	else if (world)
	{
		// idle menu: slowly let the clock run so clouds and the terminator move
		simDt = 0;
		yaw_ += (float)realDt * 0.02f;
	}

	if (world)
	{
		CameraState cs = MakeCamera(fbW, fbH);
		renderer.Render(*world, cs, opt, realTime_, simDt);
	}

	// HUD
	hud.warp = kWarps[warpIdx_];
	hud.paused = paused_;
	static const char* names[] = {"CHASE", "GROUND", "ORBITAL", "FREE"};
	hud.cameraName = names[(int)cam_];
	if (inMenu)
	{
		bool resume = false, q = false;
		MissionConfig c = cfg_;
		if (hudDraw_.DrawMenu(c, world != nullptr, resume, q))
		{
			c.startUnixMs = 0;
			Start(c);
		}
		else cfg_ = c;
		if (resume) inMenu = false;
		if (q) quit_ = true;
	}
	else if (world)
	{
		const std::string rw = hudDraw_.Draw(*world, hud, fps_);
		if (!rw.empty()) world->CommandDeorbit(rw);
	}
}
