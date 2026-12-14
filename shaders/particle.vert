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
	vec2 corner = vec2((gl_VertexID == 1 || gl_VertexID == 2 || gl_VertexID == 4) ? 1.0 : -1.0, (gl_VertexID >= 2 && gl_VertexID <= 4) ? 1.0 : -1.0);
	if (gl_VertexID == 5) corner = vec2(-1.0, 1.0);
	vUV = corner * 0.5 + 0.5;
	vParams = aParams;
	vec3 w = aPos + (uCamRight * corner.x + uCamUp * corner.y) * aParams.x;
	vWorld = w;
	gl_Position = LogDepthClip(uViewProj * vec4(w, 1.0));
	vFlogz = 1.0 + gl_Position.w;
}
