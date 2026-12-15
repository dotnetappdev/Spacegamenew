// HDR renderer: stars, photoreal Earth + site patches, vehicles, plumes, smoke, atmosphere, bloom, tonemapping.
#pragma once
#include "../engine/GL.h"
#include "../sim/Sim.h"
#include "Models.h"
#include "Terrain.h"
#include "Surface.h"
#include "Starlink.h"
#include <functional>
#include <random>

struct CameraState
{
	Orb::V3 posEcef;     // metres
	Vec3 fwd{1, 0, 0}, up{0, 0, 1};
	float fovY = 0.9f;
	int width = 1280, height = 720;
};

struct RenderOptions
{
	bool orbits = true;
	bool trails = true;
	bool starlink = true;
	bool clouds = true;
	float exposure = 0.3f;
};

struct Particle
{
	Orb::V3 pos;    // ECEF
	Orb::V3 vel;    // ECEF m/s
	float age = 0, life = 20, size = 5, growth = 3, alpha = 0.6f, heat = 0;
};

class Renderer
{
public:
	bool Init(int w, int h);
	void Resize(int w, int h);
	void Render(Orb::World& world, const CameraState& cam, const RenderOptions& opt, double realTime, double dtSim);
	/** Project an ECEF point to screen pixels; returns false when behind the camera. */
	bool Project(const Orb::V3& ecef, float& sx, float& sy) const;
	Terrain& GetTerrain() { return terrain_; }
	int maxTexSize = 8192;

private:
	void DrawStars(double theta);
	void DrawEarth(const RenderOptions& opt, double unixMs);
	void DrawTerrain();
	void DrawSites(Orb::World& w);
	void DrawBodies(Orb::World& w, double realTime);
	void DrawBody(Orb::World& w, const Orb::Body& b, double realTime);
	void DrawPlume(const Mat4& xf, int kind, float throttle, float alt, double realTime, float scale);
	void DrawModel(Model& m, const Mat4& world, const Orb::V3& worldEcef, const std::function<Mat4(const ModelPart&)>& anim = nullptr, float soot = 0, float heat = 0, const Vec3& heatDir = Vec3());
	void DrawMoon(double unixMs);
	void DrawLines(Orb::World& w, const RenderOptions& opt);
	void DrawPoints(Orb::World& w, const RenderOptions& opt);
	void UpdateParticles(Orb::World& w, double dt);
	void DrawParticles();
	void PostProcess(const RenderOptions& opt);
	void Atmosphere();
	struct PlumeCmd { Mat4 xf; int kind; float throttle, alt, scale, transmit; };
	void DrawPlumeNow(const PlumeCmd& c, double realTime);
	float ViewTransmittance(const Orb::V3& ecef) const;
	std::vector<PlumeCmd> plumes_;
	void ShadowPass(Orb::World& w, double realTime);
	Shader sShadow_;
	GLuint shadowFbo_ = 0, shadowTex_ = 0;
	int shadowSize_ = 2048;
	Mat4 shadowVP_;
	bool shadowPass_ = false;
	float shadowOn_ = 0;

	Vec3 Rel(const Orb::V3& ecef) const;
	Mat4 BodyFrame(const Orb::World& w, const Orb::Body& b) const;
	void DrawSurface();
	void DrawUpperStage(const Orb::Body& b, const Mat4& s2, const Orb::V3& posEcef, float heat, const Vec3& heatDir);
	void DrawCapsule(const Orb::Body& b, const Mat4& m, const Orb::V3& posEcef, float heat, const Vec3& heatDir, bool free);
	/** ISS body frame (X = velocity, Y = zenith, Z = starboard) at the station's position. */
	Mat4 StationFrame(Orb::World& w, const Orb::Body& iss) const;
	/** Frame for a vehicle docked to the ISS forward port (IDA-2), or false when not applicable. */
	bool DockedFrame(Orb::World& w, const Orb::Body& b, Mat4& out) const;
	Vec3 SunColorAt(const Orb::V3& ecef) const;
	Vec3 AmbientAt(const Orb::V3& ecef) const;
	void LineStrip(const std::vector<Vec3>& pts, const Vec4& color, GLenum mode = GL_LINE_STRIP);

	int w_ = 0, h_ = 0;
	Shader sStars_, sEarth_, sClouds_, sPatch_, sModel_, sPlume_, sParticle_, sLines_, sPoints_, sAtmo_, sBright_, sDown_, sUp_, sTone_, sOsm_;
	Texture tDay_, tNight_, tSpec_, tNormal_, tClouds_, tStars_, tMoon_;
	RenderTarget scene_, atmo_;
	std::vector<RenderTarget> bloom_;
	ModelLibrary lib_;
	Terrain terrain_;
	Surface surface_;
	Starlink starlink_;
	GLuint lineVao_ = 0, lineVbo_ = 0, pointVao_ = 0, pointVbo_ = 0, partVao_ = 0, partVbo_ = 0;
	std::vector<Particle> particles_;
	std::mt19937 rng_{1234};
	double spawnAcc_ = 0;

	// per-frame
	CameraState cam_;
	Mat4 view_, proj_, viewProj_, rayInv_;
	Vec3 sunDir_;
	Vec3 earthRel_;
	double theta_ = 0;
	float logF_ = 0;
	double simT_ = 0;
};
