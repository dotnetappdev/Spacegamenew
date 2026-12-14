in vec2 vUV;
in vec4 vParams;
in vec3 vWorld;
in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform vec3 uSunCol;
uniform vec3 uAmbient;
void main()
{
	vec2 p = vUV * 2.0 - 1.0;
	float r = length(p);
	float n = Noise2(vUV * 5.0 + vParams.y * 0.3) * 0.5 + Noise2(vUV * 11.0 - vParams.y * 0.2) * 0.25;
	float a = smoothstep(1.0, 0.25, r + n * 0.5) * vParams.z;
	if (a < 0.004) discard;
	vec3 smoke = vec3(0.86, 0.85, 0.83);
	vec3 col = smoke * (uSunCol * 0.22 + uAmbient * 1.2) + vec3(1.0, 0.55, 0.2) * vParams.w * 4.0;
	oColor = vec4(col, a);
	oDist = 0.0;
	gl_FragDepth = LogDepthFrag(vFlogz);
}
