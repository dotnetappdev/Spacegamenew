// Camera-facing smoke / steam billboards (instanced: aPos = centre, aCol = size, age, alpha, heat).
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aParams;
uniform mat4 uViewProj;
uniform vec3 uCamRight, uCamUp;
out vec2 vUV;
out vec4 vParams;
out vec3 vWorld;
out float vFlogz;
void main()
{
	const vec2 kCorners[6] = vec2[6](vec2(-1, -1), vec2(1, -1), vec2(1, 1), vec2(-1, -1), vec2(1, 1), vec2(-1, 1));
	vec2 corner = kCorners[gl_VertexID];
	vUV = corner * 0.5 + 0.5;
	vParams = aParams;
	vec3 w = aPos + (uCamRight * corner.x + uCamUp * corner.y) * aParams.x;
	vWorld = w;
	gl_Position = LogDepthClip(uViewProj * vec4(w, 1.0));
	vFlogz = 1.0 + gl_Position.w;
}
