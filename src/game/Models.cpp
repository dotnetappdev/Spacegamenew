#include "Models.h"
#include <cmath>

namespace Geo
{
static const float kTau = 6.2831853f;

Vec4 Col(float r, float g, float b, float rough) { return {r, g, b, rough}; }

MeshData Lathe(const std::vector<Vec2>& prof, int seg, const Vec4& col, float a0, float a1, float uvScaleZ)
{
	MeshData d;
	const int n = (int)prof.size();
	const float zMin = prof.front().y, zMax = prof.back().y;
	for (int i = 0; i < n; ++i)
	{
		// profile normal from neighbouring points
		const Vec2 p0 = prof[i > 0 ? i - 1 : i], p1 = prof[i < n - 1 ? i + 1 : i];
		const float dr = p1.x - p0.x, dz = p1.y - p0.y;
		float nr = dz, nz = -dr;
		const float l = std::sqrt(nr * nr + nz * nz);
		if (l > 0) { nr /= l; nz /= l; }
		for (int j = 0; j <= seg; ++j)
		{
			const float a = a0 + (a1 - a0) * j / seg;
			const float c = std::cos(a), s = std::sin(a);
			Vertex v;
			v.pos = Vec3(prof[i].x * c, prof[i].x * s, prof[i].y);
			v.nrm = Vec3(nr * c, nr * s, nz).Norm();
			v.uv = {(float)j / seg, uvScaleZ > 0 ? (prof[i].y - zMin) / uvScaleZ : (zMax > zMin ? (prof[i].y - zMin) / (zMax - zMin) : 0)};
			v.col = col;
			d.v.push_back(v);
		}
	}
	for (int i = 0; i < n - 1; ++i)
		for (int j = 0; j < seg; ++j)
		{
			const unsigned a = i * (seg + 1) + j, b = a + 1, c = a + (seg + 1), e = c + 1;
			d.idx.insert(d.idx.end(), {a, b, e, a, e, c});
		}
	return d;
}

MeshData Box(const Vec3& s, const Vec4& col)
{
	MeshData d;
	const Vec3 h = s * 0.5f;
	const Vec3 n[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
	for (int f = 0; f < 6; ++f)
	{
		const Vec3 nn = n[f];
		const Vec3 u = std::fabs(nn.z) > 0.5f ? Vec3(1, 0, 0) : Vec3(0, 0, 1);
		const Vec3 vv = Cross3(nn, u);
		const unsigned base = (unsigned)d.v.size();
		for (int k = 0; k < 4; ++k)
		{
			const float su = (k == 1 || k == 2) ? 1.f : -1.f, sv = (k >= 2) ? 1.f : -1.f;
			const Vec3 p = nn + u * su + vv * sv;
			Vertex v;
			v.pos = Vec3(p.x * h.x, p.y * h.y, p.z * h.z);
			v.nrm = nn;
			v.uv = {su * 0.5f + 0.5f, sv * 0.5f + 0.5f};
			v.col = col;
			d.v.push_back(v);
		}
		d.idx.insert(d.idx.end(), {base, base + 1, base + 2, base, base + 2, base + 3});
	}
	return d;
}

MeshData Slab(const std::vector<Vec2>& xz, float t, const Vec4& top, const Vec4& bottom)
{
	MeshData d;
	const int n = (int)xz.size();
	for (int side = 0; side < 2; ++side)
	{
		const float y = side == 0 ? t / 2 : -t / 2;
		const unsigned base = (unsigned)d.v.size();
		for (int i = 0; i < n; ++i)
		{
			Vertex v;
			v.pos = Vec3(xz[i].x, y, xz[i].y);
			v.nrm = Vec3(0, side == 0 ? 1.f : -1.f, 0);
			v.uv = {xz[i].x, xz[i].y};
			v.col = side == 0 ? top : bottom;
			d.v.push_back(v);
		}
		for (int i = 1; i < n - 1; ++i)
		{
			if (side == 0) d.idx.insert(d.idx.end(), {base, base + i + 1, base + i});
			else d.idx.insert(d.idx.end(), {base, base + i, base + i + 1});
		}
	}
	// edges
	for (int i = 0; i < n; ++i)
	{
		const Vec2 a = xz[i], b = xz[(i + 1) % n];
		Vec3 nn = Vec3(b.y - a.y, 0, -(b.x - a.x)).Norm();
		const unsigned base = (unsigned)d.v.size();
		const Vec3 ps[4] = {{a.x, t / 2, a.y}, {b.x, t / 2, b.y}, {b.x, -t / 2, b.y}, {a.x, -t / 2, a.y}};
		for (int k = 0; k < 4; ++k)
		{
			Vertex v;
			v.pos = ps[k];
			v.nrm = nn;
			v.col = k < 2 ? top : bottom;
			d.v.push_back(v);
		}
		d.idx.insert(d.idx.end(), {base, base + 2, base + 1, base, base + 3, base + 2});
	}
	return d;
}

MeshData UvSphere(int seg, int rings)
{
	MeshData d;
	for (int i = 0; i <= rings; ++i)
	{
		const float lat = 3.14159265f * (0.5f - (float)i / rings);
		for (int j = 0; j <= seg; ++j)
		{
			const float lon = kTau * j / seg - 3.14159265f;
			Vertex v;
			v.pos = Vec3(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat));
			v.nrm = v.pos;
			v.uv = {(float)j / seg, (float)i / rings};
			v.col = Col(1, 1, 1, 1);
			d.v.push_back(v);
		}
	}
	for (int i = 0; i < rings; ++i)
		for (int j = 0; j < seg; ++j)
		{
			const unsigned a = i * (seg + 1) + j, b = a + 1, c = a + (seg + 1), e = c + 1;
			d.idx.insert(d.idx.end(), {a, c, e, a, e, b});
		}
	return d;
}

MeshData Ring(float r0, float r1, int seg, const Vec4& col)
{
	MeshData d;
	for (int j = 0; j <= seg; ++j)
	{
		const float a = kTau * j / seg;
		for (int k = 0; k < 2; ++k)
		{
			const float r = k ? r1 : r0;
			Vertex v;
			v.pos = Vec3(r * std::cos(a), r * std::sin(a), 0);
			v.nrm = Vec3(0, 0, 1);
			v.col = col;
			d.v.push_back(v);
		}
	}
	for (int j = 0; j < seg; ++j)
	{
		const unsigned a = j * 2, b = a + 1, c = a + 2, e = a + 3;
		d.idx.insert(d.idx.end(), {a, c, e, a, e, b});
	}
	return d;
}
} // namespace Geo

using namespace Geo;

ModelPart* Model::Find(const std::string& name)
{
	for (auto& p : parts)
		if (p.name == name) return &p;
	return nullptr;
}

void Model::Add(const std::string& name, const MeshData& d, const Mat4& xf, float metal)
{
	ModelPart p;
	p.name = name;
	p.mesh.Upload(d);
	p.xf = xf;
	p.metal = metal;
	parts.push_back(std::move(p));
}

static MeshData Cylinder(float r, float z0, float z1, const Vec4& col, int seg = 48, float uvScale = 0)
{
	return Lathe({{r, z0}, {r, z1}}, seg, col, 0, 6.2831853f, uvScale);
}

static MeshData Bell(float rThroat, float rExit, float len, const Vec4& col)
{
	// bell nozzle: exit at z = -len, throat at z = 0
	std::vector<Vec2> q;
	for (int i = 0; i <= 12; ++i)
	{
		const float t = i / 12.0f; // 0 = exit, 1 = throat
		q.push_back({rThroat + (rExit - rThroat) * std::pow(1 - t, 0.75f), -len * (1 - t)});
	}
	return Lathe(q, 32, col);
}

static MeshData Ogive(float r, float z0, float len, const Vec4& col, float a0 = 0, float a1 = 6.2831853f)
{
	std::vector<Vec2> p;
	for (int i = 0; i <= 16; ++i)
	{
		const float t = i / 16.0f;
		p.push_back({r * std::sqrt(std::max(0.0f, 1 - t * t)) * (1 - 0.02f * t), z0 + len * t});
	}
	p.back().x = 0.02f;
	return Lathe(p, 48, col, a0, a1);
}

void ModelLibrary::Build()
{
	// photoreal models (tools/blender); the procedural versions below stay as fallbacks
	orbiterHi.LoadGltf(AssetPath("assets/models/orbiter.glb"));
	externalTankHi.LoadGltf(AssetPath("assets/models/external_tank.glb"));
	srbHi.LoadGltf(AssetPath("assets/models/srb.glb"));
	issHi.LoadGltf(AssetPath("assets/models/iss.glb"), 512);
	falconBoosterHi.LoadGltf(AssetPath("assets/models/falcon_booster.glb"));
	falconSideHi.LoadGltf(AssetPath("assets/models/falcon_side.glb"));
	falconStage2Hi.LoadGltf(AssetPath("assets/models/falcon_stage2.glb"));
	fairingHi.LoadGltf(AssetPath("assets/models/falcon_fairing.glb"));
	dragonHi.LoadGltf(AssetPath("assets/models/dragon.glb"));
	{
		// landing gear for the photoreal orbiter: nose gear at z = 31.1, mains at z = 14.6 (track 6.9 m),
		// wheel contact at y = -4.15 (the body reference point the simulation lands on)
		const Vec4 strut = Col(0.62f, 0.62f, 0.64f, 0.3f), tyre = Col(0.03f, 0.03f, 0.03f, 0.85f), door = Col(0.03f, 0.03f, 0.035f, 0.7f);
		MeshData g;
		auto leg = [&](const Vec3& at, float beltY, bool nose) {
			const float wr = nose ? 0.4f : 0.56f, wz = nose ? 0.22f : 0.3f;
			const float top = beltY, axle = -4.15f + wr;
			g.Append(Box(Vec3(0.28f, top - axle, 0.28f), strut), Mat4::Translate(Vec3(at.x, (top + axle) / 2, at.z)));
			g.Append(Box(Vec3(0.1f, (top - axle) * 0.7f, 0.1f), strut), Mat4::Translate(Vec3(at.x, (top + axle) / 2, at.z + 0.6f)) * Mat4::RotateX(0.5f));
			for (int s = -1; s <= 1; s += 2)
			{
				const MeshData wheel = Lathe({{0.18f, -wz}, {wr * 0.92f, -wz}, {wr, -wz * 0.6f}, {wr, wz * 0.6f}, {wr * 0.92f, wz}, {0.18f, wz}}, 24, tyre);
				g.Append(wheel, Mat4::Translate(Vec3(at.x + s * (wz + 0.05f), axle, at.z)) * Mat4::RotateY(1.5708f));
				g.Append(Lathe({{0.0f, -0.02f}, {0.2f, -0.02f}, {0.2f, 0.02f}}, 16, strut), Mat4::Translate(Vec3(at.x + s * (2 * wz + 0.06f), axle, at.z)) * Mat4::RotateY(1.5708f));
			}
			// open gear doors hanging beside the well
			for (int s = -1; s <= 1; s += 2)
				g.Append(Box(Vec3(0.04f, nose ? 0.7f : 1.0f, nose ? 1.6f : 2.8f), door), Mat4::Translate(Vec3(at.x + s * (nose ? 0.5f : 0.75f), beltY - (nose ? 0.35f : 0.5f), at.z)));
		};
		leg(Vec3(0, 0, 31.1f), -2.55f, true);
		leg(Vec3(3.45f, 0, 14.6f), -2.75f, false);
		leg(Vec3(-3.45f, 0, 14.6f), -2.75f, false);
		orbiterGear.Add("gear", g, Mat4(), 0.4f);
		// Orbiter Docking System in the forward payload bay: external airlock + docking ring (face at y = 3.3, z = 24)
		MeshData o;
		const Vec4 ods = Col(0.82f, 0.82f, 0.8f, 0.5f), ring = Col(0.6f, 0.6f, 0.62f, 0.35f);
		o.Append(Lathe({{0.0f, -1.3f}, {0.95f, -1.25f}, {0.95f, 1.9f}, {0.72f, 2.25f}}, 40, ods), Mat4::Translate(Vec3(0, 0, 24.0f)) * Mat4::RotateX(-1.5708f));
		o.Append(Lathe({{0.72f, 2.25f}, {0.8f, 2.4f}, {0.8f, 3.0f}, {0.62f, 3.3f}, {0.0f, 3.3f}}, 40, ring), Mat4::Translate(Vec3(0, 0, 24.0f)) * Mat4::RotateX(-1.5708f));
		o.Append(Box(Vec3(4.6f, 0.25f, 0.25f), ring), Mat4::Translate(Vec3(0, -0.6f, 24.0f)));
		orbiterOds.Add("ods", o, Mat4(), 0.3f);
	}

	const Vec4 white = Col(0.86f, 0.86f, 0.86f, 0.45f);
	const Vec4 black = Col(0.035f, 0.035f, 0.04f, 0.55f);
	const Vec4 engineDark = Col(0.12f, 0.12f, 0.13f, 0.35f);
	const Vec4 steel = Col(0.55f, 0.55f, 0.57f, 0.35f);
	const float R = 1.83f;

	// ---------------- Booster (first stage) ----------------
	{
		MeshData d;
		d.Append(Cylinder(R, 1.2f, 2.4f, Col(0.18f, 0.18f, 0.19f, 0.6f)), Mat4());
		d.Append(Lathe({{R * 0.9f, 1.0f}, {R, 1.2f}}, 48, engineDark), Mat4());
		d.Append(Cylinder(R, 2.4f, 41.0f, white, 48, 47.7f), Mat4());
		d.Append(Cylinder(R, 41.0f, 47.7f, black), Mat4());
		d.Append(Lathe({{R, 47.7f}, {0.0f, 47.72f}}, 48, black), Mat4());
		booster.Add("body", d);
		MeshData eng;
		const MeshData bell = Bell(0.22f, 0.46f, 1.25f, engineDark);
		eng.Append(bell, Mat4::Translate(Vec3(0, 0, 1.25f)));
		for (int i = 0; i < 8; ++i)
		{
			const float a = 6.2831853f * i / 8;
			eng.Append(bell, Mat4::Translate(Vec3(1.25f * std::cos(a), 1.25f * std::sin(a), 1.25f)));
		}
		booster.Add("engines", eng, Mat4(), 0.6f);
		// grid fins (4) at the top of the interstage, hinge on the body
		for (int i = 0; i < 4; ++i)
		{
			MeshData g;
			g.Append(Box(Vec3(1.6f, 0.12f, 1.2f), Col(0.25f, 0.25f, 0.27f, 0.4f)), Mat4::Translate(Vec3(0.8f, 0, 0)));
			for (int k = 0; k < 5; ++k) g.Append(Box(Vec3(0.05f, 0.35f, 1.2f), Col(0.2f, 0.2f, 0.22f, 0.4f)), Mat4::Translate(Vec3(0.15f + k * 0.32f, 0, 0)));
			const float a = 6.2831853f * i / 4 + 0.785f;
			booster.Add("gridfin" + std::to_string(i), g, Mat4::RotateZ(a) * Mat4::Translate(Vec3(R, 0, 46.6f)), 0.5f);
		}
		// landing legs (4): hinge at z = 1.6 on the body, stowed pointing up along the body
		for (int i = 0; i < 4; ++i)
		{
			MeshData l;
			l.Append(Box(Vec3(0.28f, 0.55f, 9.6f), Col(0.05f, 0.05f, 0.055f, 0.5f)), Mat4::Translate(Vec3(0.12f, 0, 4.8f)));
			l.Append(Box(Vec3(0.5f, 0.9f, 0.4f), Col(0.1f, 0.1f, 0.1f, 0.5f)), Mat4::Translate(Vec3(0.15f, 0, 9.6f)));
			const float a = 6.2831853f * i / 4 + 0.785f;
			booster.Add("leg" + std::to_string(i), l, Mat4::RotateZ(a) * Mat4::Translate(Vec3(R + 0.1f, 0, 1.6f)));
		}
	}
	// ---------------- Second stage ----------------
	{
		MeshData d;
		d.Append(Cylinder(R, 3.0f, 15.0f, white, 48, 15.0f), Mat4());
		d.Append(Lathe({{0.9f, 2.4f}, {R, 3.0f}}, 48, Col(0.2f, 0.2f, 0.2f, 0.5f)), Mat4());
		d.Append(Lathe({{R, 15.0f}, {1.2f, 15.6f}}, 48, Col(0.7f, 0.7f, 0.72f, 0.4f)), Mat4());
		stage2.Add("body", d);
		stage2.Add("mvac", Bell(0.35f, 1.5f, 3.0f, Col(0.14f, 0.13f, 0.13f, 0.3f)), Mat4::Translate(Vec3(0, 0, 3.0f)), 0.7f);
	}
	// ---------------- Fairing halves (5.2 m) ----------------
	{
		std::vector<Vec2> prof = {{R, 15.0f}, {2.6f, 16.0f}, {2.6f, 21.0f}};
		for (int i = 1; i <= 12; ++i)
		{
			const float t = i / 12.0f;
			prof.push_back({2.6f * std::sqrt(std::max(0.0f, 1 - t * t * 0.96f)) * (1 - 0.5f * t * t), 21.0f + 7.0f * t});
		}
		fairingA.Add("half", Lathe(prof, 32, Col(0.9f, 0.9f, 0.9f, 0.4f), -1.5708f, 1.5708f));
		fairingB.Add("half", Lathe(prof, 32, Col(0.9f, 0.9f, 0.9f, 0.4f), 1.5708f, 4.7124f));
	}
	// ---------------- Starlink stack & single satellite ----------------
	{
		MeshData d;
		for (int i = 0; i < 20; ++i)
			d.Append(Box(Vec3(2.8f, 1.4f, 0.18f), i % 2 ? Col(0.22f, 0.22f, 0.24f, 0.3f) : Col(0.5f, 0.5f, 0.52f, 0.3f)), Mat4::Translate(Vec3(0, 0, 15.8f + i * 0.2f)));
		starlinkStack.Add("stack", d, Mat4(), 0.4f);
		MeshData s;
		s.Append(Box(Vec3(2.8f, 1.4f, 0.2f), Col(0.5f, 0.5f, 0.52f, 0.3f)), Mat4());
		s.Append(Box(Vec3(0.12f, 8.0f, 2.6f), Col(0.05f, 0.07f, 0.14f, 0.2f)), Mat4::Translate(Vec3(1.5f, 4.0f, 0)));
		starlinkSat.Add("sat", s, Mat4(), 0.3f);
	}
	// ---------------- Cargo capsule (generic) ----------------
	{
		MeshData d;
		d.Append(Cylinder(R, 0.0f, 3.6f, Col(0.85f, 0.85f, 0.86f, 0.5f)), Mat4());
		d.Append(Lathe({{R, 3.6f}, {1.95f, 3.9f}, {1.1f, 7.4f}, {0.75f, 7.9f}, {0.0f, 8.1f}}, 48, Col(0.92f, 0.92f, 0.93f, 0.4f)), Mat4());
		d.Append(Lathe({{R + 0.02f, 0.4f}, {R + 0.02f, 3.2f}}, 48, Col(0.04f, 0.05f, 0.12f, 0.25f), 0.0f, 3.1416f), Mat4());
		capsule.Add("body", d);
	}
	// ---------------- Space Shuttle orbiter (fuselage axis at y=0, nose +Z, top +Y) ----------------
	{
		const Vec4 tileW = Col(0.92f, 0.92f, 0.9f, 0.6f);
		const Vec4 tileB = Col(0.03f, 0.03f, 0.035f, 0.7f);
		std::vector<Vec2> prof = {{1.5f, 0.0f}, {2.5f, 0.8f}, {2.6f, 2.0f}, {2.6f, 27.0f}, {2.4f, 30.0f}, {2.0f, 32.0f}, {1.5f, 33.6f}, {0.9f, 35.0f}, {0.3f, 36.2f}, {0.0f, 36.5f}};
		MeshData f = Lathe(prof, 64, tileW);
		for (auto& v : f.v)
		{
			v.pos.y *= 1.12f; // slightly taller than wide
			if (v.nrm.y < -0.25f) v.col = tileB;              // black belly tiles
			if (v.pos.z > 31.5f && v.pos.z < 33.6f && v.nrm.y > 0.35f) v.col = Col(0.01f, 0.01f, 0.015f, 0.1f); // cockpit windows
			if (v.pos.z > 34.5f) v.col = tileB;                // nose cap
		}
		MeshData d;
		d.Append(f, Mat4());
		// double-delta wing, lower fuselage
		const std::vector<Vec2> wing = {{-2.4f, 2.0f}, {-11.9f, 2.0f}, {-11.9f, 4.3f}, {-5.6f, 17.0f}, {-2.6f, 24.5f}, {2.6f, 24.5f}, {5.6f, 17.0f}, {11.9f, 4.3f}, {11.9f, 2.0f}, {2.4f, 2.0f}};
		MeshData w = Slab({wing[0], wing[1], wing[2], wing[3], wing[4], wing[5], wing[6], wing[7], wing[8], wing[9]}, 0.55f, tileW, tileB);
		d.Append(w, Mat4::Translate(Vec3(0, -1.6f, 0)));
		// vertical stabiliser
		const std::vector<Vec2> tail = {{0.0f, 0.4f}, {7.8f, -1.2f}, {8.0f, 1.0f}, {0.0f, 9.5f}};
		MeshData t = Slab(tail, 0.45f, tileW, tileW);
		d.Append(t, Mat4::Translate(Vec3(0, 2.4f, 0)) * Mat4::RotateZ(1.5708f) * Mat4::Translate(Vec3(0, 0, 0)));
		// OMS pods
		d.Append(Lathe({{0.2f, -0.2f}, {0.9f, 0.6f}, {0.9f, 5.0f}, {0.0f, 7.5f}}, 24, tileW), Mat4::Translate(Vec3(1.7f, 1.8f, 0)));
		d.Append(Lathe({{0.2f, -0.2f}, {0.9f, 0.6f}, {0.9f, 5.0f}, {0.0f, 7.5f}}, 24, tileW), Mat4::Translate(Vec3(-1.7f, 1.8f, 0)));
		// payload bay door lines (slightly grey strip)
		d.Append(Box(Vec3(0.05f, 0.02f, 18.0f), Col(0.6f, 0.6f, 0.6f, 0.5f)), Mat4::Translate(Vec3(0, 2.92f, 18.0f)));
		orbiter.Add("body", d);
		MeshData e;
		const MeshData ssme = Bell(0.35f, 1.15f, 3.1f, Col(0.42f, 0.42f, 0.44f, 0.3f));
		e.Append(ssme, Mat4::Translate(Vec3(0, 1.0f, 0.2f)));
		e.Append(ssme, Mat4::Translate(Vec3(1.35f, -0.9f, 0.2f)));
		e.Append(ssme, Mat4::Translate(Vec3(-1.35f, -0.9f, 0.2f)));
		e.Append(Bell(0.15f, 0.45f, 1.0f, Col(0.4f, 0.4f, 0.42f, 0.3f)), Mat4::Translate(Vec3(1.7f, 1.9f, -0.1f)));
		e.Append(Bell(0.15f, 0.45f, 1.0f, Col(0.4f, 0.4f, 0.42f, 0.3f)), Mat4::Translate(Vec3(-1.7f, 1.9f, -0.1f)));
		orbiter.Add("engines", e, Mat4(), 0.6f);
		MeshData gear;
		for (int i = 0; i < 3; ++i)
		{
			const Vec3 pos = i == 0 ? Vec3(0, -3.2f, 30.0f) : Vec3(i == 1 ? 3.0f : -3.0f, -3.4f, 9.5f);
			gear.Append(Box(Vec3(0.3f, 1.5f, 0.3f), steel), Mat4::Translate(pos + Vec3(0, 0.6f, 0)));
			gear.Append(Lathe({{0.55f, -0.25f}, {0.55f, 0.25f}}, 16, Col(0.05f, 0.05f, 0.05f, 0.8f)), Mat4::Translate(pos + Vec3(0, -0.2f, 0)) * Mat4::RotateY(1.5708f));
		}
		orbiter.Add("gear", gear, Mat4(), 0.3f);
	}
	// ---------------- External tank ----------------
	{
		std::vector<Vec2> p = {{0.5f, -0.6f}, {4.2f, 0.0f}, {4.2f, 33.0f}};
		for (int i = 1; i <= 14; ++i)
		{
			const float t = i / 14.0f;
			p.push_back({4.2f * std::sqrt(std::max(0.0f, 1 - t * t)) * (1 - 0.15f * t) + 0.25f * t, 33.0f + 13.5f * t});
		}
		p.back().x = 0.0f;
		externalTank.Add("tank", Lathe(p, 64, Col(0.58f, 0.27f, 0.08f, 0.85f), 0, 6.2831853f, 47.0f));
	}
	// ---------------- Solid rocket booster ----------------
	{
		MeshData d;
		d.Append(Lathe({{1.85f, 2.0f}, {1.85f, 38.5f}}, 40, Col(0.88f, 0.86f, 0.80f, 0.55f), 0, 6.2831853f, 45.0f), Mat4());
		d.Append(Lathe({{2.1f, 0.0f}, {1.95f, 2.0f}, {1.85f, 2.0f}}, 40, Col(0.8f, 0.78f, 0.72f, 0.55f)), Mat4());
		d.Append(Lathe({{1.85f, 38.5f}, {1.7f, 40.5f}, {1.0f, 43.0f}, {0.4f, 44.6f}, {0.0f, 45.0f}}, 40, Col(0.88f, 0.86f, 0.8f, 0.55f)), Mat4());
		for (int k = 0; k < 3; ++k) d.Append(Lathe({{1.88f, 9.0f + k * 9.0f}, {1.88f, 9.6f + k * 9.0f}}, 40, Col(0.05f, 0.05f, 0.05f, 0.6f)), Mat4());
		srb.Add("body", d);
		srb.Add("nozzle", Bell(0.6f, 1.9f, 2.6f, Col(0.18f, 0.17f, 0.16f, 0.6f)), Mat4::Translate(Vec3(0, 0, 0.0f)), 0.3f);
	}
	// ---------------- ISS (X = flight direction, Y = zenith, Z = starboard) ----------------
	{
		const Vec4 module = Col(0.88f, 0.88f, 0.86f, 0.55f);
		MeshData m;
		auto axisX = Mat4::RotateY(1.5708f);
		m.Append(Lathe({{2.2f, -20.0f}, {2.2f, 8.0f}}, 32, module), Mat4::RotateY(1.5708f) * Mat4());
		m.Append(Lathe({{2.2f, 8.0f}, {2.2f, 18.0f}}, 32, module), axisX);
		m.Append(Lathe({{1.4f, 18.0f}, {1.0f, 21.0f}}, 32, module), axisX);                       // forward docking adapter
		m.Append(Lathe({{2.0f, -36.0f}, {2.0f, -20.0f}}, 32, Col(0.85f, 0.84f, 0.8f, 0.6f)), axisX); // Russian segment
		m.Append(Lathe({{1.3f, -40.0f}, {1.3f, -36.0f}}, 32, Col(0.8f, 0.8f, 0.78f, 0.6f)), axisX);
		m.Append(Lathe({{2.2f, -4.0f}, {2.2f, 4.0f}}, 32, module), Mat4::RotateX(-1.5708f));        // nodes, starboard / port modules
		m.Append(Lathe({{2.0f, 4.0f}, {2.0f, 12.0f}}, 32, module), Mat4::RotateX(-1.5708f) * Mat4::Translate(Vec3(0, 0, -16.0f)));
		m.Append(Box(Vec3(4.0f, 4.0f, 108.0f), Col(0.6f, 0.6f, 0.62f, 0.5f)), Mat4::Translate(Vec3(0, 4.5f, 0)));           // truss
		for (int s = -1; s <= 1; s += 2)
			for (int k = 0; k < 3; ++k)
				m.Append(Box(Vec3(0.1f, 3.0f, 12.0f), Col(0.95f, 0.95f, 0.95f, 0.4f)), Mat4::Translate(Vec3(3.0f + k * 3.2f, 4.5f, s * 18.0f)) * Mat4::RotateZ(0.0f));
		// Russian arrays
		for (int s = -1; s <= 1; s += 2)
			m.Append(Box(Vec3(3.0f, 0.1f, 14.0f), Col(0.05f, 0.08f, 0.2f, 0.25f)), Mat4::Translate(Vec3(-30.0f, 0, s * 9.5f)));
		iss.Add("core", m, Mat4(), 0.15f);
		// 8 main solar array wings, grouped by truss end (rotated toward the sun by the renderer)
		for (int side = 0; side < 2; ++side)
		{
			MeshData a;
			for (int pair = 0; pair < 2; ++pair)
				for (int wing = -1; wing <= 1; wing += 2)
				{
					const float z = (side ? 1.f : -1.f) * (38.0f + pair * 14.0f);
					a.Append(Box(Vec3(11.6f, 0.08f, 35.0f), Col(0.10f, 0.075f, 0.05f, 0.32f)), Mat4::Translate(Vec3(0, wing * 19.0f, z)) * Mat4::RotateX(1.5708f));
				}
			iss.Add(side ? "arraysStbd" : "arraysPort", a, Mat4::Translate(Vec3(0, 4.5f, 0)), 0.35f);
		}
	}
	// ---------------- Drone ship (origin = deck centre) ----------------
	{
		MeshData d;
		d.Append(Box(Vec3(91.0f, 52.0f, 8.0f), Col(0.16f, 0.16f, 0.17f, 0.8f)), Mat4::Translate(Vec3(0, 0, -4.0f)));
		d.Append(Box(Vec3(3.0f, 52.0f, 5.0f), Col(0.2f, 0.2f, 0.2f, 0.8f)), Mat4::Translate(Vec3(-44.0f, 0, 2.5f)));
		d.Append(Box(Vec3(91.0f, 1.0f, 1.5f), Col(0.75f, 0.6f, 0.1f, 0.6f)), Mat4::Translate(Vec3(0, 25.5f, 0.75f)));
		d.Append(Box(Vec3(91.0f, 1.0f, 1.5f), Col(0.75f, 0.6f, 0.1f, 0.6f)), Mat4::Translate(Vec3(0, -25.5f, 0.75f)));
		d.Append(Ring(13.5f, 14.5f, 64, Col(0.85f, 0.85f, 0.85f, 0.7f)), Mat4::Translate(Vec3(0, 0, 0.02f)));
		d.Append(Box(Vec3(6.0f, 4.0f, 4.0f), Col(0.8f, 0.8f, 0.82f, 0.6f)), Mat4::Translate(Vec3(-40.0f, 18.0f, 4.5f)));
		droneShip.Add("deck", d);
	}
	// ---------------- Launch towers ----------------
	auto lattice = [&](float w, float h, const Vec4& col) {
		MeshData d;
		for (int cx = -1; cx <= 1; cx += 2)
			for (int cy = -1; cy <= 1; cy += 2)
				d.Append(Box(Vec3(0.8f, 0.8f, h), col), Mat4::Translate(Vec3(cx * w / 2, cy * w / 2, h / 2)));
		for (float z = 6; z < h; z += 6)
		{
			d.Append(Box(Vec3(w, 0.5f, 0.5f), col), Mat4::Translate(Vec3(0, w / 2, z)));
			d.Append(Box(Vec3(w, 0.5f, 0.5f), col), Mat4::Translate(Vec3(0, -w / 2, z)));
			d.Append(Box(Vec3(0.5f, w, 0.5f), col), Mat4::Translate(Vec3(w / 2, 0, z)));
			d.Append(Box(Vec3(0.5f, w, 0.5f), col), Mat4::Translate(Vec3(-w / 2, 0, z)));
			d.Append(Box(Vec3(w * 1.38f, 0.3f, 0.3f), col), Mat4::Translate(Vec3(0, w / 2, z - 3)) * Mat4::RotateY(0.785f));
		}
		return d;
	};
	{
		MeshData d = lattice(10.0f, 80.0f, Col(0.45f, 0.45f, 0.46f, 0.6f));
		d.Append(Box(Vec3(14.0f, 2.0f, 2.0f), Col(0.5f, 0.5f, 0.5f, 0.6f)), Mat4::Translate(Vec3(-8.0f, 0, 70.0f)));     // access arm
		d.Append(Box(Vec3(1.0f, 1.0f, 30.0f), Col(0.6f, 0.6f, 0.6f, 0.5f)), Mat4::Translate(Vec3(0, 0, 95.0f)));         // lightning mast
		d.Append(Box(Vec3(40.0f, 40.0f, 2.0f), Col(0.55f, 0.55f, 0.53f, 0.9f)), Mat4::Translate(Vec3(-12.0f, 0, -1.0f))); // pad deck
		padTower.Add("tower", d);
		MeshData s = lattice(6.0f, 60.0f, Col(0.5f, 0.5f, 0.52f, 0.6f));
		s.Append(Box(Vec3(30.0f, 30.0f, 2.0f), Col(0.55f, 0.55f, 0.53f, 0.9f)), Mat4::Translate(Vec3(-8.0f, 0, -1.0f)));
		padTowerSmall.Add("tower", s);
		MeshData lz;
		lz.Append(Lathe({{43.0f, -1.0f}, {43.0f, 0.0f}, {0.0f, 0.05f}}, 64, Col(0.55f, 0.55f, 0.52f, 0.9f)), Mat4());
		lz.Append(Ring(26.0f, 28.0f, 96, Col(0.95f, 0.95f, 0.95f, 0.8f)), Mat4::Translate(Vec3(0, 0, 0.08f)));
		landingPad.Add("pad", lz);
	}
	// ---------------- Plume cone & spheres ----------------
	{
		std::vector<Vec2> p;
		for (int i = 0; i <= 24; ++i)
		{
			const float t = i / 24.0f;
			p.push_back({1.0f + 1.6f * std::pow(t, 0.7f), -t});
		}
		p.back().x = 0.4f;
		MeshData c = Lathe(p, 32, Col(1, 1, 1, 1));
		for (auto& v : c.v) v.uv.y = -v.pos.z; // 0 at nozzle, 1 at tail
		plumeCone.Upload(c);
		earthSphere.Upload(UvSphere(720, 360));
		moon.Add("moon", UvSphere(64, 32));
	}
}
