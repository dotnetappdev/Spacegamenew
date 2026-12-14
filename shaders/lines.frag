in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform vec4 uColor;
void main()
{
	oColor = uColor;
	oDist = 0.0;
	gl_FragDepth = LogDepthFrag(vFlogz);
}
