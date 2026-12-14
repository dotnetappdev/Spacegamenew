layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNrm;
layout(location = 2) in vec2 aUV;
layout(location = 3) in vec4 aCol;
uniform mat4 uViewProj;
uniform mat4 uModel;
out vec3 vWorld;
out vec3 vNormal;
out vec4 vCol;
out vec2 vUV;
out float vFlogz;
void main()
{
	vec4 w = uModel * vec4(aPos, 1.0);
	vWorld = w.xyz;
	vNormal = transpose(inverse(mat3(uModel))) * aNrm;
	vCol = aCol;
	vUV = aUV;
	gl_Position = LogDepthClip(uViewProj * w);
	vFlogz = 1.0 + gl_Position.w;
}
