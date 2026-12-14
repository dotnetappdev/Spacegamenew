layout(location = 0) in vec3 aPos;
uniform mat4 uViewProj;
uniform float uRadius;
out vec3 vNormal;
out vec3 vWorld;
out float vFlogz;
void main()
{
	vNormal = aPos;
	vWorld = uEarthCenter + aPos * uRadius;
	gl_Position = LogDepthClip(uViewProj * vec4(vWorld, 1.0));
	vFlogz = 1.0 + gl_Position.w;
}
