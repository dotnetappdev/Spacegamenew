// glTF 2.0 binary loader for vehicle models (cgltf). Files are exported in game axes and metres
// by the Blender scripts in tools/blender, so no axis conversion happens here.
#define CGLTF_IMPLEMENTATION
#include <cgltf.h>
#include "Models.h"
#include <cstdio>
#include <map>

namespace
{
std::shared_ptr<Texture> LoadImage(const cgltf_image* img, bool srgb, int maxTex, std::map<std::pair<const cgltf_image*, bool>, std::shared_ptr<Texture>>& cache)
{
	if (!img || !img->buffer_view) return nullptr;
	auto key = std::make_pair(img, srgb);
	auto it = cache.find(key);
	if (it != cache.end()) return it->second;
	const cgltf_buffer_view* bv = img->buffer_view;
	auto t = std::make_shared<Texture>();
	if (!t->LoadMemory((const unsigned char*)bv->buffer->data + bv->offset, bv->size, srgb, true, maxTex)) t.reset();
	cache[key] = t;
	return t;
}
} // namespace

bool Model::LoadGltf(const std::string& path, int maxTex)
{
	cgltf_options opt = {};
	cgltf_data* data = nullptr;
	if (cgltf_parse_file(&opt, path.c_str(), &data) != cgltf_result_success) { std::fprintf(stderr, "glTF: cannot read %s\n", path.c_str()); return false; }
	if (cgltf_load_buffers(&opt, data, path.c_str()) != cgltf_result_success) { cgltf_free(data); return false; }
	std::map<std::pair<const cgltf_image*, bool>, std::shared_ptr<Texture>> cache;
	size_t tris = 0;
	for (cgltf_size ni = 0; ni < data->nodes_count; ++ni)
	{
		const cgltf_node* node = &data->nodes[ni];
		if (!node->mesh) continue;
		float world[16];
		cgltf_node_transform_world(node, world);
		Mat4 xf;
		for (int k = 0; k < 16; ++k) xf.m[k] = world[k];
		const std::string name = node->name ? node->name : (node->mesh->name ? node->mesh->name : "part");
		for (cgltf_size pi = 0; pi < node->mesh->primitives_count; ++pi)
		{
			const cgltf_primitive& prim = node->mesh->primitives[pi];
			if (prim.type != cgltf_primitive_type_triangles) continue;
			const cgltf_accessor *pos = nullptr, *nrm = nullptr, *uv = nullptr, *col = nullptr;
			for (cgltf_size a = 0; a < prim.attributes_count; ++a)
			{
				const cgltf_attribute& at = prim.attributes[a];
				if (at.type == cgltf_attribute_type_position) pos = at.data;
				else if (at.type == cgltf_attribute_type_normal) nrm = at.data;
				else if (at.type == cgltf_attribute_type_texcoord && at.index == 0) uv = at.data;
				else if (at.type == cgltf_attribute_type_color && at.index == 0) col = at.data;
			}
			if (!pos) continue;
			MeshData d;
			d.v.resize(pos->count);
			for (cgltf_size i = 0; i < pos->count; ++i)
			{
				Vertex& v = d.v[i];
				float f[4] = {0, 0, 0, 1};
				cgltf_accessor_read_float(pos, i, f, 3); v.pos = Vec3(f[0], f[1], f[2]);
				if (nrm) { cgltf_accessor_read_float(nrm, i, f, 3); v.nrm = Vec3(f[0], f[1], f[2]); }
				if (uv) { cgltf_accessor_read_float(uv, i, f, 2); v.uv = {f[0], f[1]}; }
				f[0] = f[1] = f[2] = f[3] = 1;
				if (col) cgltf_accessor_read_float(col, i, f, 4);
				v.col = {f[0], f[1], f[2], 1.0f};
			}
			if (prim.indices)
			{
				d.idx.resize(prim.indices->count);
				for (cgltf_size i = 0; i < prim.indices->count; ++i) d.idx[i] = (unsigned)cgltf_accessor_read_index(prim.indices, i);
			}
			else
			{
				d.idx.resize(pos->count);
				for (cgltf_size i = 0; i < pos->count; ++i) d.idx[i] = (unsigned)i;
			}
			if (!nrm)
			{
				// flat-ish normals from faces
				for (size_t i = 0; i + 2 < d.idx.size(); i += 3)
				{
					Vertex &a = d.v[d.idx[i]], &b = d.v[d.idx[i + 1]], &c = d.v[d.idx[i + 2]];
					const Vec3 n = Cross3(b.pos - a.pos, c.pos - a.pos);
					a.nrm = a.nrm + n; b.nrm = b.nrm + n; c.nrm = c.nrm + n;
				}
				for (auto& v : d.v) v.nrm = v.nrm.Norm();
			}
			tris += d.idx.size() / 3;
			ModelPart p;
			p.name = name;
			p.mesh.Upload(d);
			p.xf = xf;
			p.flipV = true;
			if (const cgltf_material* m = prim.material)
			{
				if (m->has_pbr_metallic_roughness)
				{
					const auto& pbr = m->pbr_metallic_roughness;
					p.baseColor = {pbr.base_color_factor[0], pbr.base_color_factor[1], pbr.base_color_factor[2], pbr.base_color_factor[3]};
					p.metal = pbr.metallic_factor;
					p.roughness = pbr.roughness_factor;
					if (pbr.base_color_texture.texture) p.albedo = LoadImage(pbr.base_color_texture.texture->image, true, maxTex, cache);
					if (pbr.metallic_roughness_texture.texture) p.mr = LoadImage(pbr.metallic_roughness_texture.texture->image, false, maxTex, cache);
				}
				if (m->normal_texture.texture) p.normalMap = LoadImage(m->normal_texture.texture->image, false, maxTex, cache);
				const float* e = m->emissive_factor;
				if (e[0] + e[1] + e[2] > 0.01f)
					p.emissiveColor = Vec3(e[0], e[1], e[2]) * (m->has_emissive_strength ? m->emissive_strength.emissive_strength : 1.0f);
			}
			parts.push_back(std::move(p));
		}
	}
	cgltf_free(data);
	loaded = !parts.empty();
	std::printf("Loaded %s: %zu parts, %zu triangles\n", path.c_str(), parts.size(), tris);
	return loaded;
}
