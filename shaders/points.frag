in vec4 vCol;
in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
void main()
{
	vec2 p = gl_PointCoord * 2.0 - 1.0;
	float a = exp(-dot(p, p) * 3.0);
	oColor = vec4(vCol.rgb * a, 1.0);
	oDist = 0.0;
	gl_FragDepth = LogDepthFrag(vFlogz);
}
