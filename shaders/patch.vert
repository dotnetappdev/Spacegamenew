layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNrm;
layout(location = 2) in vec2 aUV;
layout(location = 3) in vec4 aCol;
uniform mat4 uViewProj;
uniform vec3 uOrigin;
out vec3 vWorld;
out vec3 vNormal;
out vec2 vUV;
out vec4 vCol;
out float vFlogz;
void main()
{
	vWorld = uOrigin + aPos;
	vNormal = aNrm;
	vUV = aUV;
	vCol = aCol;
	gl_Position = LogDepthClip(uViewProj * vec4(vWorld, 1.0));
	vFlogz = 1.0 + gl_Position.w;
}
