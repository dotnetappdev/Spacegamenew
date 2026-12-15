#include "GL.h"
#include <cstdio>
#include <fstream>
#include <sstream>
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

static std::string gAssetRoot = ".";
void SetAssetRoot(const std::string& root) { gAssetRoot = root; }
std::string AssetPath(const std::string& rel) { return gAssetRoot + "/" + rel; }

std::string ReadTextFile(const std::string& path)
{
	std::ifstream f(path, std::ios::binary);
	if (!f) { std::fprintf(stderr, "Cannot read %s\n", path.c_str()); return {}; }
	std::stringstream ss;
	ss << f.rdbuf();
	return ss.str();
}

static GLuint Compile(GLenum type, const std::string& src, const std::string& name)
{
	GLuint s = glCreateShader(type);
	const char* p = src.c_str();
	glShaderSource(s, 1, &p, nullptr);
	glCompileShader(s);
	GLint ok = 0;
	glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
	if (!ok)
	{
		char log[8192];
		glGetShaderInfoLog(s, sizeof log, nullptr, log);
		std::fprintf(stderr, "Shader compile error in %s:\n%s\n", name.c_str(), log);
	}
	return s;
}

bool Shader::Load(const std::string& vertFile, const std::string& fragFile, const std::string& defines)
{
	const std::string common = ReadTextFile(AssetPath("shaders/common.glsl"));
	const std::string header = "#version 410 core\n" + defines + "\n" + common + "\n#line 1\n";
	const std::string vs = header + ReadTextFile(AssetPath("shaders/" + vertFile));
	const std::string fs = header + ReadTextFile(AssetPath("shaders/" + fragFile));
	GLuint v = Compile(GL_VERTEX_SHADER, vs, vertFile);
	GLuint f = Compile(GL_FRAGMENT_SHADER, fs, fragFile);
	id = glCreateProgram();
	glAttachShader(id, v);
	glAttachShader(id, f);
	glLinkProgram(id);
	glDeleteShader(v);
	glDeleteShader(f);
	GLint ok = 0;
	glGetProgramiv(id, GL_LINK_STATUS, &ok);
	if (!ok)
	{
		char log[8192];
		glGetProgramInfoLog(id, sizeof log, nullptr, log);
		std::fprintf(stderr, "Link error %s/%s:\n%s\n", vertFile.c_str(), fragFile.c_str(), log);
		return false;
	}
	return true;
}

GLint Shader::Loc(const char* name)
{
	auto it = locs_.find(name);
	if (it != locs_.end()) return it->second;
	const GLint l = glGetUniformLocation(id, name);
	locs_[name] = l;
	return l;
}

bool Texture::LoadFile(const std::string& path, bool srgb, bool mipmaps, bool clampEdges, int maxSize, const std::function<void(unsigned char*, int, int)>& process)
{
	int n = 0;
	stbi_set_flip_vertically_on_load(0);
	unsigned char* data = stbi_load(path.c_str(), &w, &h, &n, 4);
	if (!data) { std::fprintf(stderr, "Cannot load texture %s\n", path.c_str()); CreateSolid(128, 128, 128); return false; }
	const bool ok = Upload(data, w, h, srgb, mipmaps, clampEdges, maxSize, process);
	stbi_image_free(data);
	return ok;
}

bool Texture::LoadMemory(const unsigned char* bytes, size_t size, bool srgb, bool mipmaps, int maxSize)
{
	int n = 0;
	stbi_set_flip_vertically_on_load(0);
	unsigned char* data = stbi_load_from_memory(bytes, (int)size, &w, &h, &n, 4);
	if (!data) { CreateSolid(200, 200, 200); return false; }
	const bool ok = Upload(data, w, h, srgb, mipmaps, false, maxSize, nullptr);
	stbi_image_free(data);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT); // model textures tile in both directions
	return ok;
}

bool Texture::Upload(unsigned char* data, int iw, int ih, bool srgb, bool mipmaps, bool clampEdges, int maxSize, const std::function<void(unsigned char*, int, int)>& process)
{
	w = iw; h = ih;
	unsigned char* use = data;
	std::vector<unsigned char> scaled;
	while (maxSize > 0 && (w > maxSize || h > maxSize))
	{
		// box-downsample by 2 when the GPU cannot take the full resolution
		const int nw = w / 2, nh = h / 2;
		std::vector<unsigned char> next((size_t)nw * nh * 4);
		for (int y = 0; y < nh; ++y)
			for (int x = 0; x < nw; ++x)
				for (int c = 0; c < 4; ++c)
				{
					const int s = use[((size_t)(2 * y) * w + 2 * x) * 4 + c] + use[((size_t)(2 * y) * w + 2 * x + 1) * 4 + c] + use[((size_t)(2 * y + 1) * w + 2 * x) * 4 + c] + use[((size_t)(2 * y + 1) * w + 2 * x + 1) * 4 + c];
					next[((size_t)y * nw + x) * 4 + c] = (unsigned char)(s / 4);
				}
		scaled.swap(next);
		use = scaled.data();
		w = nw; h = nh;
	}
	if (process) process(use, w, h);
	glGenTextures(1, &id);
	glBindTexture(GL_TEXTURE_2D, id);
	glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
	glTexImage2D(GL_TEXTURE_2D, 0, srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, use);
	if (mipmaps) glGenerateMipmap(GL_TEXTURE_2D);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, mipmaps ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, clampEdges ? GL_CLAMP_TO_EDGE : GL_REPEAT);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	GLfloat aniso = 0;
	glGetFloatv(0x84FF /*GL_MAX_TEXTURE_MAX_ANISOTROPY*/, &aniso);
	if (aniso > 0) glTexParameterf(GL_TEXTURE_2D, 0x84FE /*GL_TEXTURE_MAX_ANISOTROPY*/, aniso < 16 ? aniso : 16);
	while (glGetError() != GL_NO_ERROR) {}
	return true;
}

bool Texture::Load16(const std::string& path, std::vector<unsigned short>& outData)
{
	int n = 0;
	unsigned short* d = stbi_load_16(path.c_str(), &w, &h, &n, 1);
	if (!d) return false;
	outData.assign(d, d + (size_t)w * h);
	stbi_image_free(d);
	return true;
}

void Texture::CreateSolid(unsigned char r, unsigned char g, unsigned char b, unsigned char a)
{
	const unsigned char px[4] = {r, g, b, a};
	w = h = 1;
	glGenTextures(1, &id);
	glBindTexture(GL_TEXTURE_2D, id);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
}

void MeshData::Append(const MeshData& o, const Mat4& xf)
{
	const unsigned base = (unsigned)v.size();
	Mat4 nm = xf; // assume uniform-ish scale; renormalise in shader
	nm.m[12] = nm.m[13] = nm.m[14] = 0;
	for (Vertex vv : o.v)
	{
		vv.pos = xf.TransformPoint(vv.pos);
		vv.nrm = nm.TransformPoint(vv.nrm).Norm();
		v.push_back(vv);
	}
	for (unsigned i : o.idx) idx.push_back(base + i);
}

void Mesh::Upload(const MeshData& d)
{
	if (!vao) { glGenVertexArrays(1, &vao); glGenBuffers(1, &vbo); glGenBuffers(1, &ebo); }
	glBindVertexArray(vao);
	glBindBuffer(GL_ARRAY_BUFFER, vbo);
	glBufferData(GL_ARRAY_BUFFER, d.v.size() * sizeof(Vertex), d.v.data(), GL_STATIC_DRAW);
	glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo);
	glBufferData(GL_ELEMENT_ARRAY_BUFFER, d.idx.size() * sizeof(unsigned), d.idx.data(), GL_STATIC_DRAW);
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, pos));
	glEnableVertexAttribArray(1);
	glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, nrm));
	glEnableVertexAttribArray(2);
	glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, uv));
	glEnableVertexAttribArray(3);
	glVertexAttribPointer(3, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex), (void*)offsetof(Vertex, col));
	glBindVertexArray(0);
	count = (GLsizei)d.idx.size();
}

void Mesh::Draw() const
{
	if (!vao || !count) return;
	glBindVertexArray(vao);
	glDrawElements(prim, count, GL_UNSIGNED_INT, nullptr);
}

void Mesh::Release()
{
	if (vao) { glDeleteVertexArrays(1, &vao); glDeleteBuffers(1, &vbo); glDeleteBuffers(1, &ebo); }
	vao = vbo = ebo = 0;
}

void RenderTarget::Create(int width, int height, const std::vector<GLenum>& formats, bool withDepth)
{
	Release();
	w = width; h = height;
	glGenFramebuffers(1, &fbo);
	glBindFramebuffer(GL_FRAMEBUFFER, fbo);
	std::vector<GLenum> bufs;
	for (size_t i = 0; i < formats.size(); ++i)
	{
		GLuint t;
		glGenTextures(1, &t);
		glBindTexture(GL_TEXTURE_2D, t);
		const GLenum f = formats[i];
		const GLenum base = f == GL_R32F || f == GL_R16F ? GL_RED : GL_RGBA;
		glTexImage2D(GL_TEXTURE_2D, 0, f, w, h, 0, base, GL_FLOAT, nullptr);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
		glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0 + (GLenum)i, GL_TEXTURE_2D, t, 0);
		color.push_back(t);
		bufs.push_back(GL_COLOR_ATTACHMENT0 + (GLenum)i);
	}
	if (withDepth)
	{
		glGenTextures(1, &depth);
		glBindTexture(GL_TEXTURE_2D, depth);
		glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, w, h, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
		glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, depth, 0);
	}
	if (!bufs.empty()) glDrawBuffers((GLsizei)bufs.size(), bufs.data());
	if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) std::fprintf(stderr, "Framebuffer incomplete\n");
	glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void RenderTarget::Release()
{
	for (GLuint t : color) glDeleteTextures(1, &t);
	color.clear();
	if (depth) glDeleteTextures(1, &depth);
	if (fbo) glDeleteFramebuffers(1, &fbo);
	fbo = depth = 0;
}

void DrawFullscreen()
{
	static GLuint vao = 0;
	if (!vao) glGenVertexArrays(1, &vao);
	glBindVertexArray(vao);
	glDrawArrays(GL_TRIANGLES, 0, 3);
}
