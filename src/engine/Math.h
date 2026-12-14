// Small float vector/matrix library for rendering (column-major, OpenGL conventions).
#pragma once
#include <cmath>
#include <cstring>

struct Vec2 { float x = 0, y = 0; };
struct Vec3
{
	float x = 0, y = 0, z = 0;
	Vec3() = default;
	Vec3(float ax, float ay, float az) : x(ax), y(ay), z(az) {}
	Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
	Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
	Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
	Vec3 operator*(const Vec3& o) const { return {x * o.x, y * o.y, z * o.z}; }
	Vec3 operator-() const { return {-x, -y, -z}; }
	Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
	float Len() const { return std::sqrt(x * x + y * y + z * z); }
	Vec3 Norm() const { const float l = Len(); return l > 0 ? Vec3(x / l, y / l, z / l) : Vec3(0, 0, 1); }
};
struct Vec4 { float x = 0, y = 0, z = 0, w = 0; };
inline float Dot3(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 Cross3(const Vec3& a, const Vec3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }

struct Mat4
{
	float m[16]; // column-major: m[col*4 + row]
	Mat4() { std::memset(m, 0, sizeof m); m[0] = m[5] = m[10] = m[15] = 1; }
	static Mat4 Identity() { return Mat4(); }
	float& operator()(int row, int col) { return m[col * 4 + row]; }
	float operator()(int row, int col) const { return m[col * 4 + row]; }
	Mat4 operator*(const Mat4& b) const
	{
		Mat4 r;
		for (int c = 0; c < 4; ++c)
			for (int rr = 0; rr < 4; ++rr)
			{
				float s = 0;
				for (int k = 0; k < 4; ++k) s += (*this)(rr, k) * b(k, c);
				r(rr, c) = s;
			}
		return r;
	}
	Vec3 TransformPoint(const Vec3& p) const
	{
		return {m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12], m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13], m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14]};
	}
	Vec4 Transform(const Vec4& p) const
	{
		return {m[0] * p.x + m[4] * p.y + m[8] * p.z + m[12] * p.w, m[1] * p.x + m[5] * p.y + m[9] * p.z + m[13] * p.w,
		        m[2] * p.x + m[6] * p.y + m[10] * p.z + m[14] * p.w, m[3] * p.x + m[7] * p.y + m[11] * p.z + m[15] * p.w};
	}
	static Mat4 Translate(const Vec3& t) { Mat4 r; r.m[12] = t.x; r.m[13] = t.y; r.m[14] = t.z; return r; }
	static Mat4 Scale(const Vec3& s) { Mat4 r; r.m[0] = s.x; r.m[5] = s.y; r.m[10] = s.z; return r; }
	/** Basis matrix from three axis vectors (columns) and an origin. */
	static Mat4 Basis(const Vec3& x, const Vec3& y, const Vec3& z, const Vec3& o = Vec3())
	{
		Mat4 r;
		r.m[0] = x.x; r.m[1] = x.y; r.m[2] = x.z;
		r.m[4] = y.x; r.m[5] = y.y; r.m[6] = y.z;
		r.m[8] = z.x; r.m[9] = z.y; r.m[10] = z.z;
		r.m[12] = o.x; r.m[13] = o.y; r.m[14] = o.z;
		return r;
	}
	static Mat4 RotateX(float a) { Mat4 r; const float c = std::cos(a), s = std::sin(a); r(1, 1) = c; r(1, 2) = -s; r(2, 1) = s; r(2, 2) = c; return r; }
	static Mat4 RotateY(float a) { Mat4 r; const float c = std::cos(a), s = std::sin(a); r(0, 0) = c; r(0, 2) = s; r(2, 0) = -s; r(2, 2) = c; return r; }
	static Mat4 RotateZ(float a) { Mat4 r; const float c = std::cos(a), s = std::sin(a); r(0, 0) = c; r(0, 1) = -s; r(1, 0) = s; r(1, 1) = c; return r; }
	/** Infinite-ish perspective; depth is replaced by logarithmic depth in shaders. */
	static Mat4 Perspective(float fovY, float aspect, float zn, float zf)
	{
		Mat4 r;
		const float f = 1.0f / std::tan(fovY / 2);
		r(0, 0) = f / aspect;
		r(1, 1) = f;
		r(2, 2) = (zf + zn) / (zn - zf);
		r(2, 3) = 2 * zf * zn / (zn - zf);
		r(3, 2) = -1;
		r(3, 3) = 0;
		return r;
	}
	/** View matrix for a camera at the origin looking along fwd with the given up. */
	static Mat4 LookDir(const Vec3& fwd, const Vec3& up)
	{
		const Vec3 f = fwd.Norm();
		const Vec3 s = Cross3(f, up).Norm();
		const Vec3 u = Cross3(s, f);
		Mat4 r;
		r(0, 0) = s.x; r(0, 1) = s.y; r(0, 2) = s.z;
		r(1, 0) = u.x; r(1, 1) = u.y; r(1, 2) = u.z;
		r(2, 0) = -f.x; r(2, 1) = -f.y; r(2, 2) = -f.z;
		return r;
	}
	Mat4 Inverse() const;
};

inline Mat4 Mat4::Inverse() const
{
	const float* a = m;
	float inv[16];
	inv[0] = a[5] * a[10] * a[15] - a[5] * a[11] * a[14] - a[9] * a[6] * a[15] + a[9] * a[7] * a[14] + a[13] * a[6] * a[11] - a[13] * a[7] * a[10];
	inv[4] = -a[4] * a[10] * a[15] + a[4] * a[11] * a[14] + a[8] * a[6] * a[15] - a[8] * a[7] * a[14] - a[12] * a[6] * a[11] + a[12] * a[7] * a[10];
	inv[8] = a[4] * a[9] * a[15] - a[4] * a[11] * a[13] - a[8] * a[5] * a[15] + a[8] * a[7] * a[13] + a[12] * a[5] * a[11] - a[12] * a[7] * a[9];
	inv[12] = -a[4] * a[9] * a[14] + a[4] * a[10] * a[13] + a[8] * a[5] * a[14] - a[8] * a[6] * a[13] - a[12] * a[5] * a[10] + a[12] * a[6] * a[9];
	inv[1] = -a[1] * a[10] * a[15] + a[1] * a[11] * a[14] + a[9] * a[2] * a[15] - a[9] * a[3] * a[14] - a[13] * a[2] * a[11] + a[13] * a[3] * a[10];
	inv[5] = a[0] * a[10] * a[15] - a[0] * a[11] * a[14] - a[8] * a[2] * a[15] + a[8] * a[3] * a[14] + a[12] * a[2] * a[11] - a[12] * a[3] * a[10];
	inv[9] = -a[0] * a[9] * a[15] + a[0] * a[11] * a[13] + a[8] * a[1] * a[15] - a[8] * a[3] * a[13] - a[12] * a[1] * a[11] + a[12] * a[3] * a[9];
	inv[13] = a[0] * a[9] * a[14] - a[0] * a[10] * a[13] - a[8] * a[1] * a[14] + a[8] * a[2] * a[13] + a[12] * a[1] * a[10] - a[12] * a[2] * a[9];
	inv[2] = a[1] * a[6] * a[15] - a[1] * a[7] * a[14] - a[5] * a[2] * a[15] + a[5] * a[3] * a[14] + a[13] * a[2] * a[7] - a[13] * a[3] * a[6];
	inv[6] = -a[0] * a[6] * a[15] + a[0] * a[7] * a[14] + a[4] * a[2] * a[15] - a[4] * a[3] * a[14] - a[12] * a[2] * a[7] + a[12] * a[3] * a[6];
	inv[10] = a[0] * a[5] * a[15] - a[0] * a[7] * a[13] - a[4] * a[1] * a[15] + a[4] * a[3] * a[13] + a[12] * a[1] * a[7] - a[12] * a[3] * a[5];
	inv[14] = -a[0] * a[5] * a[14] + a[0] * a[6] * a[13] + a[4] * a[1] * a[14] - a[4] * a[2] * a[13] - a[12] * a[1] * a[6] + a[12] * a[2] * a[5];
	inv[3] = -a[1] * a[6] * a[11] + a[1] * a[7] * a[10] + a[5] * a[2] * a[11] - a[5] * a[3] * a[10] - a[9] * a[2] * a[7] + a[9] * a[3] * a[6];
	inv[7] = a[0] * a[6] * a[11] - a[0] * a[7] * a[10] - a[4] * a[2] * a[11] + a[4] * a[3] * a[10] + a[8] * a[2] * a[7] - a[8] * a[3] * a[6];
	inv[11] = -a[0] * a[5] * a[11] + a[0] * a[7] * a[9] + a[4] * a[1] * a[11] - a[4] * a[3] * a[9] - a[8] * a[1] * a[7] + a[8] * a[3] * a[5];
	inv[15] = a[0] * a[5] * a[10] - a[0] * a[6] * a[9] - a[4] * a[1] * a[10] + a[4] * a[2] * a[9] + a[8] * a[1] * a[6] - a[8] * a[2] * a[5];
	float det = a[0] * inv[0] + a[1] * inv[4] + a[2] * inv[8] + a[3] * inv[12];
	Mat4 r;
	if (std::fabs(det) < 1e-30f) return r;
	det = 1.0f / det;
	for (int i = 0; i < 16; ++i) r.m[i] = inv[i] * det;
	return r;
}
