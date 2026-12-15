// Orbital Ops: entry point. Window, GL context, ImGui, main loop, screenshot mode.
#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>
#include "game/Game.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include <stb_image_write.h>

static Game* gGame = nullptr;

static void SaveScreenshot(const std::string& path, int w, int h)
{
	std::vector<unsigned char> px((size_t)w * h * 3);
	glPixelStorei(GL_PACK_ALIGNMENT, 1);
	glReadBuffer(GL_BACK);
	glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, px.data());
	stbi_flip_vertically_on_write(1);
	stbi_write_png(path.c_str(), w, h, 3, px.data(), w * 3);
	std::printf("Saved %s\n", path.c_str());
}

static std::string FindAssetRoot(const char* argv0)
{
	std::vector<std::string> candidates = {".", "..", "../..", "../../.."};
#ifdef ORBITAL_SOURCE_DIR
	candidates.insert(candidates.begin(), ORBITAL_SOURCE_DIR);
#endif
	std::string exeDir = argv0;
	const size_t s = exeDir.find_last_of("/\\");
	exeDir = s == std::string::npos ? "." : exeDir.substr(0, s);
	for (const char* rel : {"", "/..", "/../.."}) candidates.push_back(exeDir + rel);
	for (const auto& c : candidates)
	{
		FILE* f = std::fopen((c + "/shaders/common.glsl").c_str(), "rb");
		if (f) { std::fclose(f); return c; }
	}
	return ".";
}

int main(int argc, char** argv)
{
	// --- arguments (screenshot mode is used for headless verification) ---
	std::string shot;
	double met = -999;
	int width = 1600, height = 900;
	std::string mission = "falcon", camName = "chase", focus;
	float yaw = 0.6f, pitch = 0.12f, dist = 160.0f, exposure = 0.3f;
	Orb::MissionConfig cfg;
	double utcHour = -1;
	bool hideHud = false;
	for (int i = 1; i < argc; ++i)
	{
		auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
		const std::string a = argv[i];
		if (a == "--screenshot") shot = next();
		else if (a == "--met") met = std::atof(next());
		else if (a == "--size") { width = std::atoi(next()); height = std::atoi(next()); }
		else if (a == "--mission") mission = next();
		else if (a == "--cam") camName = next();
		else if (a == "--yaw") yaw = (float)std::atof(next());
		else if (a == "--pitch") pitch = (float)std::atof(next());
		else if (a == "--dist") dist = (float)std::atof(next());
		else if (a == "--exposure") exposure = (float)std::atof(next());
		else if (a == "--pad") cfg.launchSite = next();
		else if (a == "--lz") cfg.landing = next();
		else if (a == "--runway") cfg.runway = next();
		else if (a == "--cargo") cfg.payloadStarlink = false;
		else if (a == "--no-iss") cfg.rendezvousISS = false;
		else if (a == "--utc-hour") utcHour = std::atof(next());
		else if (a == "--focus") focus = next();
		else if (a == "--no-hud") hideHud = true;
		else if (a == "--heavy") cfg.heavy = true;
		else if (a == "--crewed") cfg.crewed = true;
	}
	cfg.type = mission == "shuttle" ? Orb::MissionType::Shuttle : Orb::MissionType::Falcon;
	if (cfg.type == Orb::MissionType::Shuttle) cfg.launchSite = "LC-39A";

	SetAssetRoot(FindAssetRoot(argv[0]));

	if (!glfwInit()) { std::fprintf(stderr, "glfwInit failed\n"); return 1; }
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
	glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
	glfwWindowHint(GLFW_SRGB_CAPABLE, GLFW_FALSE);
	if (!shot.empty()) glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
	GLFWwindow* win = glfwCreateWindow(width, height, "Orbital Ops", nullptr, nullptr);
	if (!win) { std::fprintf(stderr, "Could not create an OpenGL 4.1 window\n"); return 1; }
	glfwMakeContextCurrent(win);
	glfwSwapInterval(1);
	if (!gladLoadGL(glfwGetProcAddress)) { std::fprintf(stderr, "gladLoadGL failed\n"); return 1; }

	IMGUI_CHECKVERSION();
	ImGui::CreateContext();
	ImGui::GetIO().IniFilename = nullptr;
	ImGui::StyleColorsDark();
	ImGuiStyle& st = ImGui::GetStyle();
	st.WindowRounding = 6;
	st.FrameRounding = 4;
	st.Colors[ImGuiCol_Button] = ImVec4(1, 1, 1, 0.10f);
	st.Colors[ImGuiCol_ButtonHovered] = ImVec4(1, 1, 1, 0.25f);
	st.Colors[ImGuiCol_ButtonActive] = ImVec4(1, 1, 1, 0.40f);
	st.Colors[ImGuiCol_FrameBg] = ImVec4(1, 1, 1, 0.08f);
	st.Colors[ImGuiCol_Header] = ImVec4(1, 1, 1, 0.15f);
	st.Colors[ImGuiCol_HeaderHovered] = ImVec4(1, 1, 1, 0.25f);
	st.Colors[ImGuiCol_CheckMark] = ImVec4(1, 1, 1, 1);
	ImGui_ImplGlfw_InitForOpenGL(win, true);
	ImGui_ImplOpenGL3_Init("#version 410 core");

	int fbW, fbH;
	glfwGetFramebufferSize(win, &fbW, &fbH);
	Game game;
	gGame = &game;
	if (!game.Init(win, fbW, fbH)) { std::fprintf(stderr, "Renderer init failed\n"); return 1; }
	game.opt.exposure = exposure;

	if (!shot.empty())
	{
		if (utcHour >= 0)
		{
			// pick today's date at the given UTC hour so lighting is reproducible
			const time_t now = time(nullptr);
			const double day = std::floor((double)now / 86400.0) * 86400.0;
			cfg.startUnixMs = (day + utcHour * 3600.0) * 1000.0;
		}
		game.Start(cfg);
		if (met > -900) game.FastForward(met);
		CamMode m = CamMode::Chase;
		if (camName == "ground") m = CamMode::Ground;
		if (camName == "orbital") m = CamMode::Orbital;
		game.SetCamera(m, yaw, pitch, dist);
		if (focus == "booster") game.SetFocusKind(Orb::Kind::Booster);
		if (focus == "stage2") game.SetFocusKind(Orb::Kind::Stage2);
		if (focus == "orbiter") game.SetFocusKind(Orb::Kind::Orbiter);
		if (focus == "iss") game.SetFocusKind(Orb::Kind::Station);
		if (focus == "capsule") game.SetFocusKind(Orb::Kind::Capsule);
		game.hud.show = !hideHud;
		game.inMenu = camName == "menu";
		// a few frames so particles and the HUD settle
		for (int f = 0; f < 3; ++f)
		{
			ImGui_ImplOpenGL3_NewFrame();
			ImGui_ImplGlfw_NewFrame();
			ImGui::NewFrame();
			game.Frame(f == 0 ? 0.0 : 1.0 / 30.0, fbW, fbH);
			ImGui::Render();
			ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
		}
		glFinish();
		SaveScreenshot(shot, fbW, fbH);
	}
	else
	{
		glfwSetKeyCallback(win, [](GLFWwindow* w, int key, int sc, int action, int mods) {
			ImGui_ImplGlfw_KeyCallback(w, key, sc, action, mods);
			if (!ImGui::GetIO().WantCaptureKeyboard || key == GLFW_KEY_ESCAPE)
			{
				if (key == GLFW_KEY_F12 && action == GLFW_PRESS)
				{
					int fw, fh;
					glfwGetFramebufferSize(w, &fw, &fh);
					char name[64];
					std::snprintf(name, sizeof name, "screenshot_%ld.png", (long)time(nullptr));
					SaveScreenshot(name, fw, fh);
				}
				gGame->OnKey(key, action, mods);
			}
		});
		glfwSetScrollCallback(win, [](GLFWwindow* w, double dx, double dy) {
			ImGui_ImplGlfw_ScrollCallback(w, dx, dy);
			gGame->OnScroll(dy);
		});
		double last = glfwGetTime();
		while (!glfwWindowShouldClose(win) && !game.WantsQuit())
		{
			glfwPollEvents();
			const double now = glfwGetTime();
			const double dt = now - last;
			last = now;
			glfwGetFramebufferSize(win, &fbW, &fbH);
			if (fbW == 0 || fbH == 0) continue;
			ImGui_ImplOpenGL3_NewFrame();
			ImGui_ImplGlfw_NewFrame();
			ImGui::NewFrame();
			game.Frame(dt, fbW, fbH);
			ImGui::Render();
			ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
			glfwSwapBuffers(win);
		}
	}

	ImGui_ImplOpenGL3_Shutdown();
	ImGui_ImplGlfw_Shutdown();
	ImGui::DestroyContext();
	glfwDestroyWindow(win);
	glfwTerminate();
	return 0;
}
