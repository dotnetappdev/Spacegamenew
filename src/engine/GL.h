// Thin OpenGL wrappers: shaders, textures, meshes and render targets.
#pragma once
#include <glad/gl.h>
#include "Math.h"
#include <string>
#include <vector>
#include <unordered_map>
#include <functional>

std::string ReadTextFile(const std::string& path);
std::string AssetPath(const std::string& rel);
void SetAssetRoot(const std::string& root);

class Shader
{
public:
	GLuint id = 0;
	bool Load(const std::string& vertFile, const std::string& fragFile, const std::string& defines = "");
	void Use() const { glUseProgram(id); }
	GLint Loc(const char* name);
	void Set(const char* n, float v) { glUniform1f(Loc(n), v); }
	void Set(const char* n, int v) { glUniform1i(Loc(n), v); }
	void Set(const char* n, const Vec2& v) { glUniform2f(Loc(n), v.x, v.y); }
	void Set(const char* n, const Vec3& v) { glUniform3f(Loc(n), v.x, v.y, v.z); }
	void Set(const char* n, const Vec4& v) { glUniform4f(Loc(n), v.x, v.y, v.z, v.w); }
	void Set(const char* n, const Mat4& v) { glUniformMatrix4fv(Loc(n), 1, GL_FALSE, v.m); }
private:
	std::unordered_map<std::string, GLint> locs_;
};

struct Texture
{
	GLuint id = 0;
	int w = 0, h = 0;
	/** process (optional) may edit the RGBA8 pixels before upload. */
	bool Upload(unsigned char* rgba, int w, int h, bool srgb, bool mipmaps, bool clampEdges, int maxSize, const std::function<void(unsigned char*, int, int)>& process);
	bool LoadFile(const std::string& path, bool srgb, bool mipmaps = true, bool clampEdges = false, int maxSize = 0, const std::function<void(unsigned char*, int, int)>& process = nullptr);
	/** Decode an encoded image (PNG/JPEG...) held in memory. */
	bool LoadMemory(const unsigned char* bytes, size_t size, bool srgb, bool mipmaps = true, int maxSize = 0);
	bool Load16(const std::string& path, std::vector<unsigned short>& outData);
	void Bind(int unit) const { glActiveTexture(GL_TEXTURE0 + unit); glBindTexture(GL_TEXTURE_2D, id); }
	void CreateSolid(unsigned char r, unsigned char g, unsigned char b, unsigned char a = 255);
};

struct Vertex
{
	Vec3 pos;
	Vec3 nrm;
	Vec2 uv;
	Vec4 col; // rgb albedo, a = roughness
};

struct MeshData
{
	std::vector<Vertex> v;
	std::vector<unsigned> idx;
	void Append(const MeshData& o, const Mat4& xf);
};

class Mesh
{
public:
	GLuint vao = 0, vbo = 0, ebo = 0;
	GLsizei count = 0;
	GLenum prim = GL_TRIANGLES;
	void Upload(const MeshData& d);
	void Draw() const;
	void Release();
};

struct RenderTarget
{
	GLuint fbo = 0, depth = 0;
	std::vector<GLuint> color;
	int w = 0, h = 0;
	void Create(int width, int height, const std::vector<GLenum>& formats, bool withDepth);
	void Release();
	void Bind() const { glBindFramebuffer(GL_FRAMEBUFFER, fbo); glViewport(0, 0, w, h); }
};

void DrawFullscreen();
