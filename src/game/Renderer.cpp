#include "Renderer.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>

using namespace Orb;

static Vec3 F(const V3& v) { return Vec3((float)v.x, (float)v.y, (float)v.z); }

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------
bool Renderer::Init(int w, int h)
{
	GLint maxTex = 4096;
	glGetIntegerv(GL_MAX_TEXTURE_SIZE, &maxTex);
	maxTexSize = std::min(maxTexSize, (int)maxTex);
	std::printf("GL %s | %s | max texture %d\n", glGetString(GL_VERSION), glGetString(GL_RENDERER), maxTex);

	bool ok = true;
	ok &= sStars_.Load("fullscreen.vert", "stars.frag");
	ok &= sEarth_.Load("earth.vert", "earth.frag");
	ok &= sClouds_.Load("earth.vert", "clouds.frag");
	ok &= sPatch_.Load("patch.vert", "patch.frag");
	ok &= sModel_.Load("model.vert", "model.frag");
	ok &= sOsm_.Load("patch.vert", "osm.frag");
	ok &= sPlume_.Load("model.vert", "plume.frag");
	ok &= sParticle_.Load("particle.vert", "particle.frag");
	ok &= sLines_.Load("lines.vert", "lines.frag");
	ok &= sPoints_.Load("points.vert", "points.frag");
	ok &= sAtmo_.Load("fullscreen.vert", "atmosphere.frag");
	ok &= sBright_.Load("fullscreen.vert", "bright.frag");
	ok &= sDown_.Load("fullscreen.vert", "down.frag");
	ok &= sUp_.Load("fullscreen.vert", "up.frag");
	ok &= sTone_.Load("fullscreen.vert", "tonemap.frag");
	ok &= sShadow_.Load("shadow.vert", "shadow.frag");
	if (!ok) return false;

	const std::string t = AssetPath("assets/textures/");
	tDay_.LoadFile(t + "8k_earth_daymap.jpg", true, true, false, maxTexSize);
	tNight_.LoadFile(t + "8k_earth_nightmap.jpg", true, true, false, maxTexSize);
	tSpec_.LoadFile(t + "8k_earth_specular.jpg", false, true, false, maxTexSize);
	tNormal_.LoadFile(t + "8k_earth_normal.jpg", false, true, false, maxTexSize);
	tClouds_.LoadFile(t + "8k_earth_clouds.jpg", false, true, false, maxTexSize);
	tStars_.LoadFile(t + "8k_stars_milky_way.jpg", true, false, false, maxTexSize);
	tMoon_.LoadFile(t + "2k_moon.jpg", true, true, false, maxTexSize);

	lib_.Build();
	terrain_.Load(AssetPath("assets/sites"), std::min(maxTexSize, 4096));
	surface_.Load(AssetPath("assets/sites"), terrain_);

	glGenVertexArrays(1, &lineVao_);
	glGenBuffers(1, &lineVbo_);
	glBindVertexArray(lineVao_);
	glBindBuffer(GL_ARRAY_BUFFER, lineVbo_);
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vec3), nullptr);

	glGenVertexArrays(1, &pointVao_);
	glGenBuffers(1, &pointVbo_);
	glBindVertexArray(pointVao_);
	glBindBuffer(GL_ARRAY_BUFFER, pointVbo_);
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 7 * sizeof(float), nullptr);
	glEnableVertexAttribArray(1);
	glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, 7 * sizeof(float), (void*)(3 * sizeof(float)));

	glGenVertexArrays(1, &partVao_);
	glGenBuffers(1, &partVbo_);
	glBindVertexArray(partVao_);
	glBindBuffer(GL_ARRAY_BUFFER, partVbo_);
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 7 * sizeof(float), nullptr);
	glVertexAttribDivisor(0, 1);
	glEnableVertexAttribArray(1);
	glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, 7 * sizeof(float), (void*)(3 * sizeof(float)));
	glVertexAttribDivisor(1, 1);
	glBindVertexArray(0);

	// sun shadow map
	glGenTextures(1, &shadowTex_);
	glBindTexture(GL_TEXTURE_2D, shadowTex_);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, shadowSize_, shadowSize_, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_MODE, GL_COMPARE_REF_TO_TEXTURE);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_COMPARE_FUNC, GL_LEQUAL);
	glGenFramebuffers(1, &shadowFbo_);
	glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
	glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowTex_, 0);
	glDrawBuffer(GL_NONE);
	glReadBuffer(GL_NONE);
	glBindFramebuffer(GL_FRAMEBUFFER, 0);

	Resize(w, h);
	return true;
}

void Renderer::Resize(int w, int h)
{
	if (w == w_ && h == h_) return;
	w_ = std::max(w, 16);
	h_ = std::max(h, 16);
	scene_.Create(w_, h_, {GL_RGBA16F, GL_R32F}, true);
	atmo_.Create(w_, h_, {GL_RGBA16F}, false);
	glBindFramebuffer(GL_FRAMEBUFFER, atmo_.fbo);
	glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, scene_.depth, 0);
	glBindFramebuffer(GL_FRAMEBUFFER, 0);
	for (auto& b : bloom_) b.Release();
	bloom_.clear();
	int bw = w_ / 2, bh = h_ / 2;
	for (int i = 0; i < 6 && bw > 8 && bh > 8; ++i)
	{
		RenderTarget rt;
		rt.Create(bw, bh, {GL_RGBA16F}, false);
		bloom_.push_back(rt);
		bw /= 2;
		bh /= 2;
	}
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
Vec3 Renderer::Rel(const V3& ecef) const { return F(ecef - cam_.posEcef); }

bool Renderer::Project(const V3& ecef, float& sx, float& sy) const
{
	const Vec3 r = F(ecef - cam_.posEcef);
	const Vec4 c = viewProj_.Transform({r.x, r.y, r.z, 1.0f});
	if (c.w <= 0) return false;
	sx = (c.x / c.w * 0.5f + 0.5f) * cam_.width;
	sy = (1.0f - (c.y / c.w * 0.5f + 0.5f)) * cam_.height;
	return true;
}

// CPU copy of the shader's Chapman transmittance
static double ChapmanCpu(double X, double h, double cosZ)
{
	const double c = std::sqrt(X + h);
	if (cosZ >= 0) return c / (c * cosZ + 1) * std::exp(-h);
	const double x0 = std::sqrt(1 - cosZ * cosZ) * (X + h);
	const double c0 = std::sqrt(x0);
	return 2 * c0 * std::exp(X - x0) - c / (1 - c * cosZ) * std::exp(-h);
}

static const float kSunIntensity = 22.0f;

Vec3 Renderer::SunColorAt(const V3& ecef) const
{
	const double r = ecef.Len();
	const double alt = std::max(r - kRe, 0.0);
	const V3 sd(sunDir_.x, sunDir_.y, sunDir_.z);
	const double cosZ = Dot(ecef / r, sd);
	// Earth shadow (cylinder)
	if (Dot(ecef, sd) < 0 && Reject(ecef, sd).Len() < kRe) return Vec3(0, 0, 0);
	const double odR = 8000 * ChapmanCpu(kRe / 8000, alt / 8000, cosZ);
	const double odM = 1200 * ChapmanCpu(kRe / 1200, alt / 1200, cosZ);
	const double bR[3] = {5.8e-6, 13.5e-6, 33.1e-6};
	Vec3 t;
	t.x = (float)std::exp(-(bR[0] * odR + 21e-6 * 1.1 * odM));
	t.y = (float)std::exp(-(bR[1] * odR + 21e-6 * 1.1 * odM));
	t.z = (float)std::exp(-(bR[2] * odR + 21e-6 * 1.1 * odM));
	return t * kSunIntensity;
}

Vec3 Renderer::AmbientAt(const V3& ecef) const
{
	const double r = ecef.Len();
	const double alt = r - kRe;
	const V3 up = ecef / r;
	const double sunUp = Dot(up, V3(sunDir_.x, sunDir_.y, sunDir_.z));
	const float day = (float)Clamp((sunUp + 0.15) / 0.4, 0.0, 1.0);
	const float inAtmo = (float)Clamp(1.0 - alt / 60000.0, 0.0, 1.0);
	Vec3 sky = Vec3(0.35f, 0.5f, 0.85f) * (0.9f * day * inAtmo);
	Vec3 earthshine = Vec3(0.25f, 0.3f, 0.4f) * (0.25f * day * (1.0f - inAtmo) + 0.04f);
	return sky + earthshine + Vec3(0.004f, 0.004f, 0.006f);
}

void Renderer::LineStrip(const std::vector<Vec3>& pts, const Vec4& color, GLenum mode)
{
	if (pts.size() < 2) return;
	glBindVertexArray(lineVao_);
	glBindBuffer(GL_ARRAY_BUFFER, lineVbo_);
	glBufferData(GL_ARRAY_BUFFER, pts.size() * sizeof(Vec3), pts.data(), GL_STREAM_DRAW);
	sLines_.Set("uColor", color);
	glDrawArrays(mode, 0, (GLsizei)pts.size());
}

// Terrain detail levels win over coarser ones by a relative log-depth offset; everything standing on the
// ground gets the finest level's offset so it is not swallowed by the terrain.
static const float kCapsuleDockZ = 3.4f; // capsule docking face along the body-frame +Z axis
static const float kLevelBias = 1.5e-4f;
static const float kObjectBias = kLevelBias * 9.0f;
static float gBias = 0;
static Mat4 gShadowVP;
static float gShadowOn = 0;

static void SetCommon(Shader& s, float logF, const Vec3& sun, const Vec3& earth)
{
	s.Use();
	s.Set("uDepthBias", gBias);
	s.Set("uShadowMap", 5);
	s.Set("uShadowVP", gShadowVP);
	s.Set("uShadowOn", gShadowOn);
	s.Set("uLogDepthF", logF);
	s.Set("uSunDir", sun);
	s.Set("uEarthCenter", earth);
	s.Set("uSunIntensity", kSunIntensity);
}

// Body orientation in ECEF: Z = nose, Y = "top" of the vehicle
Mat4 Renderer::StationFrame(World& w, const Body& iss) const
{
	const V3 posEcef = w.EciToEcef(iss.r);
	const V3 vEcef = w.EciToEcef(iss.v);
	const V3 xAx = Reject(vEcef, posEcef.Norm()).Norm();
	const V3 yAx = posEcef.Norm();
	const V3 zAx = Cross(xAx, yAx);
	return Mat4::Basis(F(xAx), F(yAx), F(zAx), Rel(posEcef));
}

bool Renderer::DockedFrame(World& w, const Body& b, Mat4& out) const
{
	if (b.state != State::Docked || !lib_.issHi.loaded) return false;
	Body* iss = w.Find(b.dockedTo);
	if (!iss) return false;
	const Mat4 f = StationFrame(w, *iss);
	const Vec3 xAx(f.m[0], f.m[1], f.m[2]), yAx(f.m[4], f.m[5], f.m[6]), zAx(f.m[8], f.m[9], f.m[10]);
	const Vec3 org(f.m[12], f.m[13], f.m[14]);
	// forward docking adapter (IDA-2 on PMA-2) in station model coordinates, docking axis +X
	const Vec3 port = org + xAx * 17.75f + yAx * -6.07f + zAx * -0.05f;
	if (b.kind == Kind::Orbiter)
	{
		// orbiter docked by the ODS in its payload bay: nose to zenith, bay facing the station
		const Vec3 Z = yAx, Y = -xAx, X = Cross3(Y, Z);
		// ODS docking face: model (0, 3.3, 24.0), drawn with the (0, 4.15, -14.6) body-frame offset
		out = Mat4::Basis(X, Y, Z, port - Y * (3.3f + 4.15f) - Z * (24.0f - 14.6f));
		return true;
	}
	if (b.kind == Kind::Capsule)
	{
		const Vec3 Z = -xAx, Y = yAx, X = Cross3(Y, Z);
		out = Mat4::Basis(X, Y, Z, port - Z * kCapsuleDockZ);
		return true;
	}
	return false;
}

void Renderer::DrawCapsule(const Body& b, const Mat4& m, const V3& posEcef, float heat, const Vec3& heatDir, bool free)
{
	if (!lib_.dragonHi.loaded) { DrawModel(lib_.capsule, m, posEcef, nullptr, 0, heat, heatDir); return; }
	// nose cone hinges open on orbit (and while docked) to expose the docking adapter
	const bool open = free && b.Altitude() > 150000.0 && heat < 0.01f;
	DrawModel(lib_.dragonHi, m, posEcef, [&](const ModelPart& p) {
		if (p.name == "nosecone" && open) return p.xf * Mat4::RotateY(2.1f);
		return p.xf;
	}, 0, heat, heatDir);
}

void Renderer::DrawUpperStage(const Body& b, const Mat4& s2, const V3& posEcef, float heat, const Vec3& heatDir)
{
	DrawModel(lib_.falconStage2Hi.loaded ? lib_.falconStage2Hi : lib_.stage2, s2, posEcef, nullptr, 0, heat, heatDir);
	if (b.attach & Body::AttFairing)
	{
		if (lib_.fairingHi.loaded) DrawModel(lib_.fairingHi, s2, posEcef);
		else { DrawModel(lib_.fairingA, s2, posEcef); DrawModel(lib_.fairingB, s2, posEcef); }
	}
	if (b.attach & Body::AttStarlink) DrawModel(lib_.starlinkStack, s2, posEcef);
	if (b.attach & Body::AttCapsule) DrawCapsule(b, s2 * Mat4::Translate(Vec3(0, 0, 15.6f)), posEcef, 0, Vec3(), false);
}

Mat4 Renderer::BodyFrame(const World& w, const Body& b) const
{
	const V3 posEcef = w.EciToEcef(b.r);
	V3 z = w.EciToEcef(b.att).Norm();
	const V3 up = posEcef.Norm();
	V3 ref = Reject(up, z);
	if (ref.Len() < 0.05)
	{
		const V3 vEcef = w.EciToEcef(b.v - Cross(V3(0, 0, kOmega), b.r));
		ref = Reject(vEcef.Len() > 1 ? -vEcef : LocalFrame(posEcef).east, z);
		if (ref.Len() < 1e-6) ref = Reject(LocalFrame(posEcef).east, z);
	}
	ref = ref.Norm();
	V3 y = ref;
	if (b.kind == Kind::ShuttleStack)
	{
		// roll program: rotate the reference about the nose by (roll), heads-down at roll = pi
		const V3 x0 = Cross(ref, z);
		y = ref * std::cos(b.roll) + x0 * std::sin(b.roll);
		if (b.roll < 1e-3) y = LocalFrame(posEcef).north; // on the pad the orbiter faces north
		y = Reject(y, z).Norm();
	}
	else if (b.kind == Kind::Orbiter && b.liftAccel.Len() > 1e-3 && b.Altitude() < 130000)
	{
		y = Reject(w.EciToEcef(b.liftAccel), z).Norm();
	}
	else if (b.kind == Kind::Orbiter && b.state == State::Docked)
	{
		const V3 vEcef = w.EciToEcef(b.v);
		y = Reject(-vEcef, z).Norm();
	}
	const V3 x = Cross(y, z).Norm();
	const Vec3 o = Rel(posEcef);
	return Mat4::Basis(F(x), F(y), F(z), o);
}

// ---------------------------------------------------------------------------
// Frame
// ---------------------------------------------------------------------------
void Renderer::Render(World& w, const CameraState& cam, const RenderOptions& opt, double realTime, double dtSim)
{
	cam_ = cam;
	Resize(cam.width, cam.height);
	theta_ = w.Theta(w.t);
	simT_ = w.t;
	const V3 sunEci = SunDirectionEci(w.UnixMs());
	sunDir_ = F(RotZ(sunEci, -theta_)).Norm();
	earthRel_ = F(-cam.posEcef);
	const float zFar = 1e10f;
	logF_ = 2.0f / std::log2(zFar + 1.0f);
	view_ = Mat4::LookDir(cam.fwd, cam.up);
	proj_ = Mat4::Perspective(cam.fovY, (float)w_ / h_, 0.1f, zFar);
	viewProj_ = proj_ * view_;
	// well-conditioned inverse for per-pixel view rays (direction only)
	rayInv_ = (Mat4::Perspective(cam.fovY, (float)w_ / h_, 1.0f, 100.0f) * view_).Inverse();

	UpdateParticles(w, dtSim);
	ShadowPass(w, realTime);

	scene_.Bind();
	const float clearC[4] = {0, 0, 0, 1};
	const float clearD[4] = {1e20f, 0, 0, 0};
	glClearBufferfv(GL_COLOR, 0, clearC);
	glClearBufferfv(GL_COLOR, 1, clearD);
	glClearDepth(1.0);
	glClear(GL_DEPTH_BUFFER_BIT);

	glDisable(GL_DEPTH_TEST);
	glDisable(GL_BLEND);
	DrawStars(theta_);
	glEnable(GL_DEPTH_TEST);
	glDepthFunc(GL_LEQUAL);
	DrawMoon(w.UnixMs());
	gBias = 0;
	DrawEarth(opt, w.UnixMs());
	DrawTerrain();
	gBias = kObjectBias;
	DrawSurface();
	DrawSites(w);
	plumes_.clear();
	DrawBodies(w, realTime);
	gBias = 0;
	glDisable(GL_BLEND);
	glDepthMask(GL_TRUE);

	// atmosphere over the opaque scene, then transparent effects on top (depth-tested against the scene)
	Atmosphere();
	atmo_.Bind();
	glEnable(GL_DEPTH_TEST);
	glDepthFunc(GL_LEQUAL);
	gBias = kObjectBias;
	DrawLines(w, opt);
	DrawPoints(w, opt);
	DrawParticles();
	for (const PlumeCmd& c : plumes_) DrawPlumeNow(c, realTime);
	gBias = 0;
	glDisable(GL_BLEND);
	glDepthMask(GL_TRUE);
	PostProcess(opt);
}

void Renderer::DrawStars(double theta)
{
	SetCommon(sStars_, logF_, sunDir_, earthRel_);
	sStars_.Set("uInvViewProj", rayInv_);
	sStars_.Set("uTheta", (float)theta);
	sStars_.Set("uStarIntensity", 0.35f);
	sStars_.Set("uStars", 0);
	tStars_.Bind(0);
	glDepthMask(GL_FALSE);
	DrawFullscreen();
	glDepthMask(GL_TRUE);
}

void Renderer::DrawMoon(double unixMs)
{
	const V3 mEcef = RotZ(MoonPositionEci(unixMs), -theta_);
	const Vec3 rel = Rel(mEcef);
	const float r = 1737400.0f;
	SetCommon(sModel_, logF_, sunDir_, earthRel_);
	sModel_.Set("uViewProj", viewProj_);
	sModel_.Set("uModel", Mat4::Translate(rel) * Mat4::Scale(Vec3(r, r, r)));
	sModel_.Set("uSunCol", Vec3(1, 1, 1) * kSunIntensity * 0.9f);
	sModel_.Set("uAmbient", Vec3(0.0f, 0.0f, 0.0f));
	sModel_.Set("uMetal", 0.0f);
	sModel_.Set("uEmissive", Vec3());
	sModel_.Set("uHeat", 0.0f);
	sModel_.Set("uSoot", 0.0f);
	glDisable(GL_CULL_FACE);
	lib_.moon.parts[0].mesh.Draw();
}

void Renderer::DrawEarth(const RenderOptions& opt, double unixMs)
{
	const double camAlt = cam_.posEcef.Len() - kRe;
	const float cloudOffset = (float)std::fmod(unixMs / 86400000.0 * 0.02, 1.0); // slow drift
	SetCommon(sEarth_, logF_, sunDir_, earthRel_);
	sEarth_.Set("uViewProj", viewProj_);
	sEarth_.Set("uRadius", (float)kRe);
	sEarth_.Set("uDay", 0); tDay_.Bind(0);
	sEarth_.Set("uNight", 1); tNight_.Bind(1);
	sEarth_.Set("uSpec", 2); tSpec_.Bind(2);
	sEarth_.Set("uNormalMap", 3); tNormal_.Bind(3);
	sEarth_.Set("uClouds", 4); tClouds_.Bind(4);
	const float cloudFade = opt.clouds ? (float)Clamp((camAlt - 15000.0) / 40000.0, 0.0, 1.0) : 0.0f;
	sEarth_.Set("uCloudShadow", cloudFade);
	sEarth_.Set("uCloudOffset", cloudOffset);
	glEnable(GL_CULL_FACE);
	glCullFace(GL_BACK);
	glFrontFace(GL_CCW);
	lib_.earthSphere.Draw();
	glDisable(GL_CULL_FACE);

	if (cloudFade > 0.01f)
	{
		SetCommon(sClouds_, logF_, sunDir_, earthRel_);
		sClouds_.Set("uViewProj", viewProj_);
		sClouds_.Set("uRadius", (float)(kRe + 6000.0));
		sClouds_.Set("uClouds", 0); tClouds_.Bind(0);
		sClouds_.Set("uCloudOffset", cloudOffset);
		sClouds_.Set("uCloudAlpha", cloudFade);
		glEnable(GL_BLEND);
		glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
		glColorMaski(1, GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
		glDepthMask(GL_FALSE);
		glEnable(GL_CULL_FACE);
		lib_.earthSphere.Draw();
		glDisable(GL_CULL_FACE);
		glDepthMask(GL_TRUE);
		glColorMaski(1, GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
		glDisable(GL_BLEND);
	}
}

void Renderer::DrawTerrain()
{
	SetCommon(sPatch_, logF_, sunDir_, earthRel_);
	sPatch_.Set("uViewProj", viewProj_);
	sPatch_.Set("uImagery", 0);
	sPatch_.Set("uNight", 1); tNight_.Bind(1);
	sPatch_.Set("uSpec", 2); tSpec_.Bind(2);
	sPatch_.Set("uWater", 3);
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glColorMaski(1, GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
	const double camAlt = cam_.posEcef.Len() - kRe;
	static const char* dbgMaxZoom = std::getenv("ORB_TERRAIN_MAXZOOM");
	const int maxZoom = dbgMaxZoom ? std::atoi(dbgMaxZoom) : 99;
	for (auto& p : terrain_.Patches())
	{
		if (p.zoom > maxZoom) continue;
		const double d = (p.originEcef - cam_.posEcef).Len();
		// skip patches far over the horizon or too small to matter
		const double horizon = std::sqrt(std::max(0.0, 2 * kRe * std::max(camAlt, 100.0))) + p.radius * 1.2;
		if (d > horizon + 200000) continue;
		if (p.radius / std::max(d, 1.0) < 0.004) continue;
		sPatch_.Set("uOrigin", Rel(p.originEcef));
		sPatch_.Set("uDepthBias", kLevelBias * (p.zoom - 8));
		p.imagery.Bind(0);
		p.water.Bind(3);
		sPatch_.Set("uTexSize", Vec2{(float)p.imagery.w, (float)p.imagery.h});
		// the global city-lights map is ~4 km per texel: only meaningful on the coarse levels
		sPatch_.Set("uLightsScale", p.zoom <= 9 ? 0.6f : (p.zoom <= 12 ? 0.3f : 0.0f));
		p.mesh.Draw();
	}
	glColorMaski(1, GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
	glDisable(GL_BLEND);
	// distance attachment for terrain: redraw depth-only into the distance buffer is not needed (globe distance is close enough)
}

// OpenStreetMap roads, runways, aprons and buildings around the high-detail sites
void Renderer::DrawSurface()
{
	const double camAlt = cam_.posEcef.Len() - kRe;
	if (camAlt > 80000) return;
	for (SurfaceSite& s : surface_.Sites())
	{
		const double d = (s.originEcef - cam_.posEcef).Len();
		if (d > 60000) continue;
		if (shadowPass_)
		{
			if (d > 8000) continue;
			sShadow_.Use();
			sShadow_.Set("uLightVP", shadowVP_);
			sShadow_.Set("uModel", Mat4::Translate(Rel(s.originEcef)));
			s.mesh.Draw();
			continue;
		}
		SetCommon(sOsm_, logF_, sunDir_, earthRel_);
		sOsm_.Set("uViewProj", viewProj_);
		sOsm_.Set("uOrigin", Rel(s.originEcef));
		sOsm_.Set("uSunCol", SunColorAt(s.originEcef));
		sOsm_.Set("uAmbient", AmbientAt(s.originEcef));
		const Vec3 up = F(s.originEcef.Norm());
		sOsm_.Set("uNightLights", (float)Clamp((-Dot3(sunDir_, up) + 0.02) / 0.08, 0.0, 1.0));
		glDisable(GL_CULL_FACE);
		s.mesh.Draw();
	}
}

void Renderer::DrawModel(Model& m, const Mat4& world, const V3& worldEcef, const std::function<Mat4(const ModelPart&)>& anim, float soot, float heat, const Vec3& heatDir)
{
	if (shadowPass_)
	{
		sShadow_.Use();
		sShadow_.Set("uLightVP", shadowVP_);
		for (auto& p : m.parts)
		{
			if (p.emissive) continue;
			sShadow_.Set("uModel", world * (anim ? anim(p) : p.xf));
			p.mesh.Draw();
		}
		return;
	}
	SetCommon(sModel_, logF_, sunDir_, earthRel_);
	sModel_.Set("uViewProj", viewProj_);
	sModel_.Set("uSunCol", SunColorAt(worldEcef));
	sModel_.Set("uAmbient", AmbientAt(worldEcef));
	sModel_.Set("uSoot", soot);
	sModel_.Set("uHeat", heat);
	sModel_.Set("uHeatDir", heatDir);
	sModel_.Set("uAlbedo", 6);
	sModel_.Set("uMRMap", 7);
	sModel_.Set("uNormalMap", 8);
	glDisable(GL_CULL_FACE);
	for (auto& p : m.parts)
	{
		const Mat4 local = anim ? anim(p) : p.xf;
		sModel_.Set("uModel", world * local);
		sModel_.Set("uMetal", p.metal);
		sModel_.Set("uEmissive", p.emissiveColor);
		sModel_.Set("uBaseColor", p.baseColor);
		sModel_.Set("uRoughMul", p.roughness);
		sModel_.Set("uUseAlbedo", p.albedo ? 1 : 0);
		sModel_.Set("uUseMR", p.mr ? 1 : 0);
		sModel_.Set("uUseNormal", p.normalMap ? 1 : 0);
		sModel_.Set("uFlipV", p.flipV ? 1 : 0);
		if (p.albedo) p.albedo->Bind(6);
		if (p.mr) p.mr->Bind(7);
		if (p.normalMap) p.normalMap->Bind(8);
		p.mesh.Draw();
	}
}

// Launch towers, landing zones and drone ships at their real positions
void Renderer::DrawSites(World& w)
{
	auto siteFrame = [&](double lat, double lon, double elev, double headingDeg) {
		const V3 p = LatLonToEcef(lat, lon, elev);
		const Enu e = LocalFrame(p);
		const double a = headingDeg * kDeg;
		const V3 x = e.east * std::cos(a) - e.north * std::sin(a);
		const V3 y = e.east * std::sin(a) + e.north * std::cos(a);
		return std::make_pair(p, Mat4::Basis(F(x), F(y), F(e.up), Rel(p)));
	};
	const double camAlt = cam_.posEcef.Len() - kRe;
	if (camAlt > 400000) return;
	for (const Site& s : LaunchSites())
	{
		auto [p, xf] = siteFrame(s.lat, s.lon, s.elev, 0);
		if ((p - cam_.posEcef).Len() > 150000) continue;
		DrawModel(s.id == "SLC-4E" ? lib_.padTowerSmall : lib_.padTower, xf * Mat4::Translate(Vec3(-14, 6, 0)), p);
	}
	for (const Site& s : BoosterLandingSites())
	{
		if (s.type != Site::LandingPad) continue;
		auto [p, xf] = siteFrame(s.lat, s.lon, s.elev, 0);
		if ((p - cam_.posEcef).Len() > 150000) continue;
		DrawModel(lib_.landingPad, xf, p);
	}
	if (w.boosterTargetIsShip && w.Met() > 0)
	{
		double lat, lon, alt;
		EcefToLatLon(w.boosterTargetEcef, lat, lon, alt);
		auto [p, xf] = siteFrame(lat, lon, 2.0, 30.0);
		if (w.boosterTargetEcef.Len() > 1 && (p - cam_.posEcef).Len() < 200000)
		{
			// gentle heave and roll on the swell
			const float heave = 0.4f * (float)std::sin(simT_ * 0.7), rollA = 0.012f * (float)std::sin(simT_ * 0.53);
			DrawModel(lib_.droneShip, xf * Mat4::Translate(Vec3(0, 0, heave)) * Mat4::RotateY(rollA), p);
		}
	}
}

void Renderer::DrawPlume(const Mat4& xf, int kind, float throttle, float alt, double realTime, float scale)
{
	(void)realTime;
	// world position of the nozzle, for haze attenuation
	const V3 at = cam_.posEcef + V3(xf.m[12], xf.m[13], xf.m[14]);
	plumes_.push_back({xf, kind, throttle, alt, scale, ViewTransmittance(at)});
}

float Renderer::ViewTransmittance(const V3& ecef) const
{
	// optical depth of the camera -> object segment (Rayleigh + Mie, green channel)
	const int n = 8;
	double od = 0;
	const V3 d = ecef - cam_.posEcef;
	const double len = d.Len();
	for (int i = 0; i < n; ++i)
	{
		const V3 x = cam_.posEcef + d * ((i + 0.5) / n);
		const double h = std::max(0.0, x.Len() - kRe);
		od += (13.5e-6 * std::exp(-h / 8000.0) + 21e-6 * 1.1 * std::exp(-h / 1200.0)) * len / n;
	}
	return (float)std::exp(-od);
}

void Renderer::DrawPlumeNow(const PlumeCmd& c, double realTime)
{
	const Mat4& xf = c.xf;
	const int kind = c.kind;
	const float throttle = c.throttle, alt = c.alt, scale = c.scale;
	// kind: 0 kerolox (orange), 1 hydrolox SSME (blue-white, diamonds), 2 solid (bright), 3 vacuum kerolox, 4 small RCS/OMS
	const float vac = (float)Clamp(alt / 60000.0, 0.0, 1.0);
	Vec3 plume, core;
	float len, rad, diamonds = 0, inten = 1;
	switch (kind)
	{
	case 1: plume = Vec3(0.35f, 0.5f, 1.0f); core = Vec3(1.0f, 0.9f, 0.8f); len = 18 + 40 * vac; rad = 1.0f + 6 * vac; diamonds = 1 - vac; inten = 2.0f; break;
	case 2: plume = Vec3(1.0f, 0.6f, 0.25f); core = Vec3(1.0f, 0.95f, 0.85f); len = 70 + 120 * vac; rad = 1.6f + 10 * vac; inten = 7.0f; break;
	case 3: plume = Vec3(0.9f, 0.45f, 0.18f); core = Vec3(1.0f, 0.8f, 0.6f); len = 30 + 60 * vac; rad = 1.3f + 10 * vac; inten = 1.0f; break;
	case 4: plume = Vec3(0.7f, 0.7f, 1.0f); core = Vec3(1, 1, 1); len = 3; rad = 0.25f; inten = 1.5f; break;
	default: plume = Vec3(1.0f, 0.5f, 0.15f); core = Vec3(1.0f, 0.85f, 0.55f); len = 28 + 80 * vac; rad = 1.0f + 9 * vac; diamonds = 0.6f * (1 - vac); inten = 4.0f; break;
	}
	len *= (0.6f + 0.4f * throttle) * scale;
	rad *= scale;
	SetCommon(sPlume_, logF_, sunDir_, earthRel_);
	sPlume_.Set("uViewProj", viewProj_);
	sPlume_.Set("uModel", xf * Mat4::Scale(Vec3(rad, rad, len)));
	sPlume_.Set("uPlumeColor", plume);
	sPlume_.Set("uCoreColor", core);
	sPlume_.Set("uTime", (float)std::fmod(realTime, 1000.0));
	sPlume_.Set("uIntensity", inten * (0.5f + 0.5f * throttle) * (1.0f - 0.6f * vac) * c.transmit);
	sPlume_.Set("uDiamonds", diamonds);
	sPlume_.Set("uVacuum", vac);
	glEnable(GL_BLEND);
	glBlendFunc(GL_ONE, GL_ONE);
	glDepthMask(GL_FALSE);
	glColorMaski(1, GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
	lib_.plumeCone.Draw();
	glColorMaski(1, GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
	glDepthMask(GL_TRUE);
	glDisable(GL_BLEND);
}

void Renderer::DrawBodies(World& w, double realTime)
{
	// opaque first
	for (auto& bp : w.bodies) DrawBody(w, *bp, realTime);
}

void Renderer::DrawBody(World& w, const Body& b, double realTime)
{
	const V3 posEcef = w.EciToEcef(b.r);
	const double dist = (posEcef - cam_.posEcef).Len();
	if (dist > 3.0e6 && b.kind != Kind::Station) return;          // too far to see as a model
	if (b.state == State::Crashed && b.kind != Kind::Booster && b.kind != Kind::Orbiter) return;
	if ((b.state == State::Splashed || b.state == State::Crashed) && b.Altitude() < 10) { if (b.kind != Kind::Booster) return; }
	Mat4 frame = BodyFrame(w, b);
	DockedFrame(w, b, frame);
	const float alt = (float)b.Altitude();
	const V3 vAirEcef = w.EciToEcef(w.AirVelocity(b));
	const float speed = (float)vAirEcef.Len();
	const float heat = (float)Clamp((speed - 2500.0) / 4500.0, 0.0, 1.0) * (float)Clamp(1.0 - std::fabs(alt - 70000.0) / 35000.0, 0.0, 1.0);
	const Vec3 heatDir = F(vAirEcef.Norm());
	const bool firing = b.enginesOn > 0 && b.throttle > 0 && b.prop > 0;
	const float thr = (float)b.throttle;
	const double legT = b.legs ? Clamp((simT_ - 0) * 1.0, 0.0, 1.0) : 0.0;
	(void)legT;

	switch (b.kind)
	{
	case Kind::FalconStack:
	case Kind::Booster:
	{
		const float soot = b.kind == Kind::Booster ? (float)Clamp((w.t - b.spawnT) / 300.0, 0.15, 0.8) : 0.0f;
		const bool fins = b.gridFins;
		const bool legs = b.legs;
		auto boosterAnim = [&](const ModelPart& p) {
			if (p.name.rfind("gridfin", 0) == 0)
				return fins ? p.xf : p.xf * Mat4::RotateY(-1.45f); // stowed: folded flat along the body
			if (p.name.rfind("leg", 0) == 0)
				return legs ? p.xf * Mat4::RotateY(2.55f) : p.xf;
			return p.xf;
		};
		const bool sideBooster = (b.attach & Body::AttNosecone) && lib_.falconSideHi.loaded;
		if (sideBooster) DrawModel(lib_.falconSideHi, frame, posEcef, boosterAnim, soot, heat, heatDir);
		else DrawModel(lib_.falconBoosterHi.loaded ? lib_.falconBoosterHi : lib_.booster, frame, posEcef, boosterAnim, soot, heat, heatDir);
		if ((b.attach & Body::AttSideBoosters) && lib_.falconSideHi.loaded)
		{
			// Heavy: side cores 4.27 m either side, attach fittings facing the centre core
			auto stowed = [&](const ModelPart& p) { return p.name.rfind("gridfin", 0) == 0 ? p.xf * Mat4::RotateY(-1.45f) : p.xf; };
			DrawModel(lib_.falconSideHi, frame * Mat4::Translate(Vec3(-4.27f, 0, 0)) * Mat4::RotateZ(3.14159f), posEcef, stowed);
			DrawModel(lib_.falconSideHi, frame * Mat4::Translate(Vec3(4.27f, 0, 0)), posEcef, stowed);
			if (firing && b.extraThrust > 0)
				for (float sx : {-4.27f, 4.27f}) DrawPlume(frame * Mat4::Translate(Vec3(sx, 0, 0.1f)), 0, thr, alt, realTime, 1.9f);
		}
		if (b.attach & Body::AttStage2)
		{
			const Mat4 s2 = frame * Mat4::Translate(Vec3(0, 0, 44.7f));
			DrawUpperStage(b, s2, posEcef, 0, Vec3());
		}
		if (firing)
		{
			const int kind = 0;
			const float sc = b.enginesOn >= 9 ? 1.9f : (b.enginesOn >= 3 ? 1.3f : 0.75f);
			DrawPlume(frame * Mat4::Translate(Vec3(0, 0, 0.1f)), kind, thr, alt, realTime, sc);
		}
		break;
	}
	case Kind::Stage2:
	{
		DrawUpperStage(b, frame, posEcef, heat, heatDir);
		if (firing) DrawPlume(frame * Mat4::Translate(Vec3(0, 0, 0.0f)), 3, thr, std::max(alt, 60000.0f), realTime, 1.0f);
		break;
	}
	case Kind::Fairing:
		if (lib_.fairingHi.loaded)
		{
			const std::string keep = b.name.back() == 'A' ? "halfA" : "halfB";
			DrawModel(lib_.fairingHi, frame * Mat4::Translate(Vec3(0, 0, -21.0f)), posEcef, [&](const ModelPart& p) { return p.name == keep ? p.xf : Mat4::Scale(Vec3(0, 0, 0)); });
		}
		else DrawModel(b.name.back() == 'A' ? lib_.fairingA : lib_.fairingB, frame * Mat4::Translate(Vec3(0, 0, -21.0f)), posEcef);
		break;
	case Kind::Payload:
	{
		// a "train" of satellites slowly spreading out after deploy
		const double age = w.t - b.spawnT;
		const V3 vdir = w.EciToEcef(b.v).Norm();
		for (int i = 0; i < 22; ++i)
		{
			const V3 p = posEcef - vdir * (i * (1.2 + age * 0.08)) + LocalFrame(posEcef).up * (std::sin(i * 1.7) * age * 0.01);
			const Mat4 f = Mat4::Basis(Vec3(frame.m[0], frame.m[1], frame.m[2]), Vec3(frame.m[4], frame.m[5], frame.m[6]), Vec3(frame.m[8], frame.m[9], frame.m[10]), Rel(p));
			DrawModel(lib_.starlinkSat, f * Mat4::RotateZ(i * 0.3f + (float)age * 0.01f * i), p);
		}
		break;
	}
	case Kind::Capsule:
		DrawCapsule(b, frame * Mat4::Translate(Vec3(0, 0, -4)), posEcef, heat, heatDir, true);
		if (firing) DrawPlume(frame * Mat4::Translate(Vec3(0, 0, -4)), 4, 1, alt, realTime, 1.0f);
		break;
	case Kind::ShuttleStack:
	{
		const bool hi = lib_.orbiterHi.loaded && lib_.externalTankHi.loaded && lib_.srbHi.loaded;
		DrawModel(hi ? lib_.externalTankHi : lib_.externalTank, frame, posEcef);
		const Mat4 orb = frame * (hi ? Mat4::Translate(Vec3(0, 7.75f, -4.5f)) : Mat4::Translate(Vec3(0, 7.4f, 4.0f)));
		if (hi) DrawModel(lib_.orbiterHi, orb, posEcef);
		else DrawModel(lib_.orbiter, orb, posEcef, [&](const ModelPart& p) { return p.name == "gear" ? Mat4::Scale(Vec3(0, 0, 0)) : p.xf; });
		if (b.attach & Body::AttSrb)
		{
			const Mat4 l = frame * Mat4::Translate(Vec3(6.35f, 0, -2.6f)), r = frame * Mat4::Translate(Vec3(-6.35f, 0, -2.6f));
			if (hi)
			{
				// the NASA booster's attach fittings face -X in model space: turn each to face the tank
				DrawModel(lib_.srbHi, frame * Mat4::Translate(Vec3(6.35f, 0, 0)) * Mat4::RotateZ(3.14159f), posEcef);
				DrawModel(lib_.srbHi, frame * Mat4::Translate(Vec3(-6.35f, 0, 0)), posEcef);
			}
			else
			{
				DrawModel(lib_.srb, l, posEcef);
				DrawModel(lib_.srb, r, posEcef);
			}
			if (b.extraThrust > 0)
			{
				DrawPlume(l * Mat4::Translate(Vec3(0, 0, -2.4f)), 2, 1, alt, realTime, 1.0f);
				DrawPlume(r * Mat4::Translate(Vec3(0, 0, -2.4f)), 2, 1, alt, realTime, 1.0f);
			}
		}
		if (firing)
		{
			if (hi)
			{
				const Vec3 e[3] = {Vec3(0, 1.79f, 1.78f), Vec3(1.35f, -0.77f, 1.78f), Vec3(-1.35f, -0.77f, 1.78f)};
				for (const Vec3& o : e) DrawPlume(orb * Mat4::Translate(o), 1, thr, alt, realTime, 0.8f);
			}
			else
			{
				const Vec3 e[3] = {Vec3(0, 7.4f + 1.0f, 4.0f - 3.0f), Vec3(1.35f, 7.4f - 0.9f, 4.0f - 3.0f), Vec3(-1.35f, 7.4f - 0.9f, 4.0f - 3.0f)};
				for (const Vec3& o : e) DrawPlume(frame * Mat4::Translate(o), 1, thr, alt, realTime, 0.8f);
			}
		}
		break;
	}
	case Kind::Orbiter:
	{
		const bool gear = b.gearDown;
		if (lib_.orbiterHi.loaded)
		{
			const Mat4 orb = frame * Mat4::Translate(Vec3(0, 4.15f, -14.6f));
			// payload bay doors open while on orbit (hinges along the sill, 2.72 m either side, y = 1.06)
			const float open = (float)Clamp((alt - 140000.0) / 20000.0, 0.0, 1.0) * 2.9f;
			DrawModel(lib_.orbiterHi, orb, posEcef, [&](const ModelPart& p) {
				if (p.name == "doorPort") return Mat4::Translate(Vec3(2.72f, 1.063f, 0)) * Mat4::RotateZ(-open) * Mat4::Translate(Vec3(-2.72f, -1.063f, 0));
				if (p.name == "doorStbd") return Mat4::Translate(Vec3(-2.72f, 1.063f, 0)) * Mat4::RotateZ(open) * Mat4::Translate(Vec3(2.72f, -1.063f, 0));
				return p.xf;
			}, 0, heat, heatDir);
			if (gear) DrawModel(lib_.orbiterGear, orb, posEcef);
			if (open > 0.01f) DrawModel(lib_.orbiterOds, orb, posEcef);
			if (firing) { DrawPlume(orb * Mat4::Translate(Vec3(2.24f, 3.27f, 1.66f)), 4, 1, alt, realTime, 2.0f); DrawPlume(orb * Mat4::Translate(Vec3(-2.24f, 3.27f, 1.66f)), 4, 1, alt, realTime, 2.0f); }
		}
		else
		{
			const Mat4 orb = frame * Mat4::Translate(Vec3(0, 4.15f, -9.5f));
			DrawModel(lib_.orbiter, orb, posEcef, [&](const ModelPart& p) { return p.name == "gear" && !gear ? Mat4::Scale(Vec3(0, 0, 0)) : p.xf; }, 0, heat, heatDir);
			if (firing) { DrawPlume(orb * Mat4::Translate(Vec3(1.7f, 1.9f, -1.1f)), 4, 1, alt, realTime, 2.0f); DrawPlume(orb * Mat4::Translate(Vec3(-1.7f, 1.9f, -1.1f)), 4, 1, alt, realTime, 2.0f); }
		}
		if (b.chute)
		{
			// drag chute behind the tail
			const Vec3 back = F(-vAirEcef.Norm());
			const Vec3 tail = Rel(posEcef) + Vec3(frame.m[8], frame.m[9], frame.m[10]) * -9.0f;
			const Mat4 cf = Mat4::Basis(Vec3(frame.m[0], frame.m[1], frame.m[2]), Vec3(frame.m[4], frame.m[5], frame.m[6]), -back, tail + back * 45.0f);
			Model chute;
			static Model chuteModel;
			if (chuteModel.parts.empty()) chuteModel.Add("c", Geo::Lathe({{0.2f, -3.0f}, {6.0f, 0.0f}, {6.2f, 0.6f}}, 32, Geo::Col(0.9f, 0.45f, 0.1f, 0.9f)));
			DrawModel(chuteModel, cf, posEcef);
		}
		break;
	}
	case Kind::SRB:
		if (lib_.srbHi.loaded) DrawModel(lib_.srbHi, frame * Mat4::Translate(Vec3(0, 0, -19.4f)), posEcef, nullptr, 0.4f);
		else DrawModel(lib_.srb, frame * Mat4::Translate(Vec3(0, 0, -22)), posEcef, nullptr, 0.4f);
		break;
	case Kind::ExternalTank:
		DrawModel(lib_.externalTankHi.loaded ? lib_.externalTankHi : lib_.externalTank, frame * Mat4::Translate(Vec3(0, 0, -23)), posEcef, nullptr, 0, heat, heatDir);
		break;
	case Kind::Station:
	{
		const Mat4 f = StationFrame(w, b);
		const Vec3 xAx(f.m[0], f.m[1], f.m[2]), yAx(f.m[4], f.m[5], f.m[6]);
		// solar arrays track the sun about the truss (Z) axis
		const float ang = (float)std::atan2(Dot3(sunDir_, xAx), Dot3(sunDir_, yAx));
		if (lib_.issHi.loaded)
		{
			// alpha joints turn the wings about the truss axis (through (2.2, -1.6)); at rest the wings lie
			// fore-aft with their cells facing zenith (+Y), so turn +Y toward the Sun
			const float alpha = (float)std::atan2(-Dot3(sunDir_, xAx), Dot3(sunDir_, yAx));
			const Mat4 piv = Mat4::Translate(Vec3(2.2f, -1.6f, 0)) * Mat4::RotateZ(alpha) * Mat4::Translate(Vec3(-2.2f, 1.6f, 0));
			DrawModel(lib_.issHi, f, posEcef, [&](const ModelPart& p) {
				if (p.name == "arraysPort" || p.name == "arraysStbd") return piv * p.xf;
				return p.xf;
			});
		}
		else
			DrawModel(lib_.iss, f, posEcef, [&](const ModelPart& p) {
				if (p.name == "arraysPort" || p.name == "arraysStbd") return p.xf * Mat4::RotateZ(-ang);
				return p.xf;
			});
		break;
	}
	default: break;
	}
}

void Renderer::DrawLines(World& w, const RenderOptions& opt)
{
	SetCommon(sLines_, logF_, sunDir_, earthRel_);
	sLines_.Set("uViewProj", viewProj_);
	glEnable(GL_BLEND);
	glBlendFunc(GL_ONE, GL_ONE);
	glDepthMask(GL_FALSE);
	glColorMaski(1, GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
	const double camAlt = cam_.posEcef.Len() - kRe;
	std::vector<Vec3> pts;
	if (opt.trails)
	{
		for (auto& bp : w.bodies)
		{
			const Body& b = *bp;
			if (b.trailEcef.size() < 2 || b.kind == Kind::Station || b.kind == Kind::Fairing || b.state == State::Docked) continue;
			pts.clear();
			for (const V3& p : b.trailEcef) pts.push_back(Rel(p));
			if (b.Active()) pts.push_back(Rel(w.EciToEcef(b.r)));
			Vec4 c = {1.0f, 0.55f, 0.15f, 1};
			if (b.kind == Kind::Booster) c = {0.2f, 0.8f, 1.0f, 1};
			if (b.kind == Kind::Stage2 || b.kind == Kind::Orbiter) c = {1.0f, 0.85f, 0.3f, 1};
			if (b.kind == Kind::SRB || b.kind == Kind::ExternalTank) c = {0.6f, 0.6f, 0.6f, 1};
			const float k = camAlt > 200000 ? 1.0f : 0.5f;
			LineStrip(pts, {c.x * k, c.y * k, c.z * k, 1});
		}
	}
	if (opt.orbits)
	{
		for (auto& bp : w.bodies)
		{
			const Body& b = *bp;
			bool show = b.kind == Kind::Station || (b.id == w.focusId && b.Active() && b.Altitude() > 90000);
			// the orbit line runs straight through the vehicle: hide it in close-up views
			if ((w.EciToEcef(b.r) - cam_.posEcef).Len() < 20000) show = false;
			if (!show) continue;
			const OrbitElems o = ComputeOrbit(b.r, b.v);
			if (!o.bound || o.peri < -kRe * 0.9) continue;
			// sample the conic in its plane
			const V3 hN = Cross(b.r, b.v).Norm();
			const double rm = b.r.Len();
			const double vr = Dot(b.v, b.r) / rm;
			const V3 eVec = (b.r * (Dot(b.v, b.v) - kMu / rm) - b.v * (rm * vr)) / kMu;
			const V3 pAx = eVec.Len() > 1e-6 ? eVec.Norm() : b.r.Norm();
			const V3 qAx = Cross(hN, pAx);
			const double p = o.a * (1 - o.e * o.e);
			pts.clear();
			for (int i = 0; i <= 256; ++i)
			{
				const double nu = 2 * kPi * i / 256;
				const double r = p / (1 + o.e * std::cos(nu));
				const V3 pe = (pAx * std::cos(nu) + qAx * std::sin(nu)) * r;
				pts.push_back(Rel(RotZ(pe, -theta_)));
			}
			const Vec4 c = b.kind == Kind::Station ? Vec4{0.25f, 0.9f, 0.5f, 1} : Vec4{1.0f, 0.9f, 0.4f, 1};
			LineStrip(pts, c);
		}
	}
	glColorMaski(1, GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
	glDepthMask(GL_TRUE);
	glDisable(GL_BLEND);
}

void Renderer::DrawPoints(World& w, const RenderOptions& opt)
{
	std::vector<float> data;
	const V3 sd(sunDir_.x, sunDir_.y, sunDir_.z);
	auto add = [&](const V3& ecef, const Vec3& col, float size) {
		const Vec3 r = Rel(ecef);
		data.insert(data.end(), {r.x, r.y, r.z, col.x, col.y, col.z, size});
	};
	auto lit = [&](const V3& ecef) { return !(Dot(ecef, sd) < 0 && Reject(ecef, sd).Len() < kRe); };
	if (opt.starlink)
	{
		starlink_.Update(w.UnixMs() / 1000.0 - 1.7e9);
		const auto& ps = starlink_.Positions();
		for (const V3& pe : ps)
		{
			const V3 p = RotZ(pe, -theta_);
			const double d = (p - cam_.posEcef).Len();
			const bool l = lit(p);
			const float b = l ? (float)Clamp(2.5e6 / d, 0.25, 3.0) : 0.04f;
			add(p, Vec3(0.75f, 0.85f, 1.0f) * b, l ? 2.5f : 1.5f);
		}
	}
	// runway edge lights, threshold lights and pad floodlights (brighter at night)
	{
		const double camAlt = cam_.posEcef.Len() - kRe;
		if (camAlt < 60000)
		{
			for (const Site& r : Runways())
			{
				const V3 c = LatLonToEcef(r.lat, r.lon, r.elev + 1.0);
				const double d = (c - cam_.posEcef).Len();
				if (d > 60000) continue;
				const Enu e = LocalFrame(c);
				const double a = r.heading * kDeg;
				const V3 along = e.north * std::cos(a) + e.east * std::sin(a);
				const V3 side = Cross(e.up, along);
				const bool night = Dot(c.Norm(), sd) < 0.05;
				const float k = night ? 1.0f : 0.15f;
				const int n = (int)(r.length / 60.0);
				for (int i = 0; i <= n; ++i)
				{
					const double s = -r.length / 2 + r.length * i / n;
					for (int sgn = -1; sgn <= 1; sgn += 2)
						add(c + along * s + side * (sgn * (r.width / 2 + 3)), Vec3(1.0f, 0.85f, 0.55f) * (3.0f * k), 2.5f);
				}
				for (int i = -8; i <= 8; ++i)
					for (int end = -1; end <= 1; end += 2)
						add(c + along * (end * (r.length / 2 + 2)) + side * (i * r.width / 17.0), (end < 0 ? Vec3(0.3f, 1.0f, 0.4f) : Vec3(1.0f, 0.2f, 0.15f)) * (3.0f * k), 2.5f);
			}
			for (const Site& s : LaunchSites())
			{
				const V3 c = LatLonToEcef(s.lat, s.lon, s.elev + 30.0);
				if ((c - cam_.posEcef).Len() > 60000 || Dot(c.Norm(), sd) > 0.05) continue;
				const Enu e = LocalFrame(c);
				for (int i = 0; i < 4; ++i)
				{
					const double a = i * kPi / 2 + 0.4;
					add(c + (e.east * std::cos(a) + e.north * std::sin(a)) * 180.0, Vec3(1.0f, 0.95f, 0.85f) * 12.0f, 4.0f);
				}
			}
		}
	}
	// ISS as a bright point when far away
	if (Body* iss = w.Find(w.issId))
	{
		const V3 p = w.EciToEcef(iss->r);
		const double d = (p - cam_.posEcef).Len();
		if (d > 20000) add(p, Vec3(1.0f, 0.95f, 0.8f) * (lit(p) ? 6.0f : 0.3f), 5.0f);
	}
	// other vehicles far away
	for (auto& bp : w.bodies)
	{
		const Body& b = *bp;
		if (b.kind == Kind::Station || !b.Active()) continue;
		const V3 p = w.EciToEcef(b.r);
		if ((p - cam_.posEcef).Len() > 30000) add(p, b.id == w.focusId ? Vec3(1.0f, 0.8f, 0.3f) * 6.0f : Vec3(0.8f, 0.8f, 0.8f) * 2.0f, b.id == w.focusId ? 6.0f : 3.5f);
	}
	if (data.empty()) return;
	SetCommon(sPoints_, logF_, sunDir_, earthRel_);
	sPoints_.Set("uViewProj", viewProj_);
	glEnable(GL_PROGRAM_POINT_SIZE);
	glEnable(GL_BLEND);
	glBlendFunc(GL_ONE, GL_ONE);
	glDepthMask(GL_FALSE);
	glColorMaski(1, GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
	glBindVertexArray(pointVao_);
	glBindBuffer(GL_ARRAY_BUFFER, pointVbo_);
	glBufferData(GL_ARRAY_BUFFER, data.size() * sizeof(float), data.data(), GL_STREAM_DRAW);
	glDrawArrays(GL_POINTS, 0, (GLsizei)(data.size() / 7));
	glColorMaski(1, GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
	glDepthMask(GL_TRUE);
	glDisable(GL_BLEND);
}

// ---------------------------------------------------------------------------
// Smoke, steam and contrails
// ---------------------------------------------------------------------------
void Renderer::UpdateParticles(World& w, double dt)
{
	if (dt <= 0) return;
	dt = std::min(dt, 0.5);
	std::uniform_real_distribution<double> U(-1.0, 1.0);
	for (auto& p : particles_)
	{
		p.age += (float)dt;
		p.pos += p.vel * dt;
		p.vel = p.vel * std::exp(-dt * 0.6);
		p.size += p.growth * (float)dt;
		p.heat = std::max(0.0f, p.heat - (float)dt * 2.0f);
	}
	particles_.erase(std::remove_if(particles_.begin(), particles_.end(), [](const Particle& p) { return p.age > p.life; }), particles_.end());

	for (auto& bp : w.bodies)
	{
		const Body& b = *bp;
		const bool firing = (b.enginesOn > 0 && b.throttle > 0 && b.prop > 0) || b.extraThrust > 0;
		const double alt = b.Altitude();
		if (!firing || alt > 45000) continue;
		if (b.kind == Kind::Stage2 || b.kind == Kind::Orbiter || b.kind == Kind::Capsule) continue;
		const V3 pos = w.EciToEcef(b.r);
		const V3 down = w.EciToEcef(b.thrustDir).Norm() * -1.0;
		const V3 up = pos.Norm();
		const double rate = (alt < 300 ? 120.0 : 35.0) * (b.extraThrust > 0 ? 2.0 : 1.0);
		const double n = rate * dt;
		const int count = (int)n + ((U(rng_) * 0.5 + 0.5) < (n - (int)n) ? 1 : 0);
		for (int i = 0; i < count && particles_.size() < 7000; ++i)
		{
			Particle p;
			const double hg = alt - 0.0;
			V3 jitter(U(rng_), U(rng_), U(rng_));
			if (hg < 250 && b.state != State::Pad)
			{
				// ground interaction: billowing clouds rolling out sideways
				const Enu f = LocalFrame(pos);
				const double a = U(rng_) * kPi;
				p.pos = pos - up * hg + up * 4.0;
				p.vel = (f.east * std::cos(a) + f.north * std::sin(a)) * (35 + 25 * U(rng_)) + up * (6 + 4 * U(rng_));
				p.size = 12; p.growth = 7; p.life = 30; p.alpha = 0.55f; p.heat = 0.6f;
			}
			else if (b.state == State::Pad)
			{
				const Enu f = LocalFrame(pos);
				const double a = U(rng_) * kPi;
				p.pos = pos + up * 2.0;
				p.vel = (f.east * std::cos(a) + f.north * std::sin(a)) * (25 + 15 * U(rng_)) + up * (5 + 5 * U(rng_));
				p.size = 8; p.growth = 6; p.life = 25; p.alpha = 0.5f; p.heat = 0.3f;
			}
			else
			{
				const double off = (b.extraThrust > 0 ? 60.0 : 25.0) * (0.5 + 0.5 * U(rng_));
				p.pos = pos + down * off + jitter * 3.0;
				p.vel = down * 20.0 + jitter * 4.0;
				p.size = b.extraThrust > 0 ? 9.0f : 5.0f;
				p.growth = b.extraThrust > 0 ? 3.5f : 2.2f;
				p.life = alt < 15000 ? 45.0f : 25.0f;
				p.alpha = (float)Clamp(1.0 - alt / 40000.0, 0.15, 0.6);
				p.heat = 0.7f;
			}
			particles_.push_back(p);
		}
	}
}

void Renderer::DrawParticles()
{
	if (particles_.empty()) return;
	// sort back-to-front for alpha blending
	std::vector<std::pair<float, const Particle*>> order;
	order.reserve(particles_.size());
	for (const auto& p : particles_) order.push_back({(float)(p.pos - cam_.posEcef).Len(), &p});
	std::sort(order.begin(), order.end(), [](auto& a, auto& b) { return a.first > b.first; });
	std::vector<float> data;
	data.reserve(order.size() * 7);
	for (auto& [d, p] : order)
	{
		const Vec3 r = Rel(p->pos);
		const float fade = std::min(1.0f, p->age * 2.0f) * (1.0f - p->age / p->life);
		data.insert(data.end(), {r.x, r.y, r.z, p->size, p->age, p->alpha * fade, p->heat});
	}
	SetCommon(sParticle_, logF_, sunDir_, earthRel_);
	sParticle_.Set("uViewProj", viewProj_);
	const Vec3 right = Cross3(cam_.fwd, cam_.up).Norm();
	const Vec3 upv = Cross3(right, cam_.fwd).Norm();
	sParticle_.Set("uCamRight", right);
	sParticle_.Set("uCamUp", upv);
	const V3 refPos = order.back().second->pos;
	sParticle_.Set("uSunCol", SunColorAt(refPos));
	sParticle_.Set("uAmbient", AmbientAt(refPos));
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glDepthMask(GL_FALSE);
	glColorMaski(1, GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
	glBindVertexArray(partVao_);
	glBindBuffer(GL_ARRAY_BUFFER, partVbo_);
	glBufferData(GL_ARRAY_BUFFER, data.size() * sizeof(float), data.data(), GL_STREAM_DRAW);
	glDrawArraysInstanced(GL_TRIANGLES, 0, 6, (GLsizei)(data.size() / 7));
	glColorMaski(1, GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
	glDepthMask(GL_TRUE);
	glDisable(GL_BLEND);
}

// ---------------------------------------------------------------------------
// Post: atmosphere -> bloom -> tonemap
// ---------------------------------------------------------------------------
void Renderer::Atmosphere()
{
	glDisable(GL_DEPTH_TEST);
	glDisable(GL_BLEND);
	glDepthMask(GL_FALSE);
	atmo_.Bind();
	SetCommon(sAtmo_, logF_, sunDir_, earthRel_);
	sAtmo_.Set("uInvViewProj", rayInv_);
	sAtmo_.Set("uScene", 0);
	static const char* dbg = std::getenv("ORB_ATMO_DEBUG");
	sAtmo_.Set("uDebug", dbg ? std::atoi(dbg) : 0);
	sAtmo_.Set("uDist", 1);
	glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, scene_.color[0]);
	glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, scene_.color[1]);
	DrawFullscreen();
	glDepthMask(GL_TRUE);
}

void Renderer::PostProcess(const RenderOptions& opt)
{
	glDisable(GL_DEPTH_TEST);
	// bloom chain
	GLuint src = atmo_.color[0];
	int sw = w_, sh = h_;
	for (size_t i = 0; i < bloom_.size(); ++i)
	{
		bloom_[i].Bind();
		Shader& s = i == 0 ? sBright_ : sDown_;
		s.Use();
		s.Set("uSrc", 0);
		if (i == 0) s.Set("uThreshold", 1.2f);
		else s.Set("uTexel", Vec2{1.0f / sw, 1.0f / sh});
		glActiveTexture(GL_TEXTURE0);
		glBindTexture(GL_TEXTURE_2D, src);
		DrawFullscreen();
		src = bloom_[i].color[0];
		sw = bloom_[i].w; sh = bloom_[i].h;
	}
	glEnable(GL_BLEND);
	glBlendFunc(GL_ONE, GL_ONE);
	for (int i = (int)bloom_.size() - 2; i >= 0; --i)
	{
		bloom_[i].Bind();
		sUp_.Use();
		sUp_.Set("uSrc", 0);
		sUp_.Set("uTexel", Vec2{1.0f / bloom_[i + 1].w, 1.0f / bloom_[i + 1].h});
		glActiveTexture(GL_TEXTURE0);
		glBindTexture(GL_TEXTURE_2D, bloom_[i + 1].color[0]);
		DrawFullscreen();
	}
	glDisable(GL_BLEND);

	glBindFramebuffer(GL_FRAMEBUFFER, 0);
	glViewport(0, 0, cam_.width, cam_.height);
	sTone_.Use();
	sTone_.Set("uScene", 0);
	sTone_.Set("uBloom", 1);
	sTone_.Set("uExposure", opt.exposure);
	sTone_.Set("uBloomStrength", 0.08f);
	glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, atmo_.color[0]);
	glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, bloom_.empty() ? atmo_.color[0] : bloom_[0].color[0]);
	DrawFullscreen();
	glEnable(GL_DEPTH_TEST);
}

// ---------------------------------------------------------------------------
// Sun shadows: an orthographic depth map centred on the focused vehicle
// ---------------------------------------------------------------------------
void Renderer::ShadowPass(World& w, double realTime)
{
	gShadowOn = 0;
	shadowOn_ = 0;
	const Body* f = w.Find(w.focusId);
	if (!f) return;
	const V3 fe = w.EciToEcef(f->r);
	if ((fe - cam_.posEcef).Len() > 6000) return;           // too far for vehicle-scale shadows to matter
	if (Dot(fe.Norm(), V3(sunDir_.x, sunDir_.y, sunDir_.z)) < -0.02) return;  // night side
	const Vec3 L = sunDir_;
	const Vec3 centre = Rel(fe + w.EciToEcef(f->att) * 25.0);
	const float R = 120.0f, dist = 1500.0f;
	const Vec3 eye = centre + L * dist;
	const Vec3 upHint = std::fabs(L.z) > 0.9f ? Vec3(1, 0, 0) : Vec3(0, 0, 1);
	Mat4 ortho;
	const float n = 1.0f, fa = 3000.0f;
	ortho(0, 0) = 1.0f / R;
	ortho(1, 1) = 1.0f / R;
	ortho(2, 2) = -2.0f / (fa - n);
	ortho(2, 3) = -(fa + n) / (fa - n);
	shadowVP_ = ortho * Mat4::LookDir(-L, upHint) * Mat4::Translate(-eye);

	glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
	glViewport(0, 0, shadowSize_, shadowSize_);
	glClear(GL_DEPTH_BUFFER_BIT);
	glEnable(GL_DEPTH_TEST);
	glDepthFunc(GL_LESS);
	glDepthMask(GL_TRUE);
	glDisable(GL_BLEND);
	glEnable(GL_POLYGON_OFFSET_FILL);
	glPolygonOffset(1.5f, 3.0f);
	shadowPass_ = true;
	DrawSurface();
	DrawSites(w);
	DrawBodies(w, realTime);
	shadowPass_ = false;
	plumes_.clear();
	glDisable(GL_POLYGON_OFFSET_FILL);
	glBindFramebuffer(GL_FRAMEBUFFER, 0);

	glActiveTexture(GL_TEXTURE5);
	glBindTexture(GL_TEXTURE_2D, shadowTex_);
	glActiveTexture(GL_TEXTURE0);
	gShadowVP = shadowVP_;
	gShadowOn = 1;
	shadowOn_ = 1;
}
