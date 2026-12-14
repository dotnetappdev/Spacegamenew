layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aCol;   // rgb brightness, a = size px
uniform mat4 uViewProj;
out vec4 vCol;
out float vFlogz;
void main()
{
	gl_Position = LogDepthClip(uViewProj * vec4(aPos, 1.0));
	gl_PointSize = aCol.a;
	vCol = aCol;
	vFlogz = 1.0 + gl_Position.w;
}
