// Procedural 3D models (all dimensions in metres). Model space: +Z = nose / thrust axis, +Y = "top".
#pragma once
#include "../engine/GL.h"
#include <string>
#include <vector>

namespace Geo
{
Vec4 Col(float r, float g, float b, float rough);
/** Surface of revolution around +Z: profile = (radius, z) pairs from bottom to top. */
MeshData Lathe(const std::vector<Vec2>& profile, int seg, const Vec4& col, float a0 = 0, float a1 = 6.2831853f, float uvScaleZ = 0);
MeshData Box(const Vec3& size, const Vec4& col);
/** Flat polygon (in the XZ plane, convex or simple fan from first vertex) extruded along Y. */
MeshData Slab(const std::vector<Vec2>& xz, float thickness, const Vec4& top, const Vec4& bottom);
MeshData UvSphere(int seg, int rings);
MeshData Ring(float r0, float r1, int seg, const Vec4& col);
}

/** A named piece of a model with its rest transform; some pieces are animated by the renderer. */
struct ModelPart
{
	std::string name;
	Mesh mesh;
	Mat4 xf;
	float metal = 0;
	bool emissive = false;
	Vec3 emissiveColor;
};

struct Model
{
	std::vector<ModelPart> parts;
	ModelPart* Find(const std::string& name);
	void Add(const std::string& name, const MeshData& d, const Mat4& xf = Mat4(), float metal = 0);
};

struct ModelLibrary
{
	Model booster, stage2, fairingA, fairingB, starlinkStack, starlinkSat, capsule;
	Model orbiter, externalTank, srb, iss, droneShip, padTower, padTowerSmall, landingPad, moon;
	Mesh plumeCone;
	Mesh earthSphere;
	void Build();
};
