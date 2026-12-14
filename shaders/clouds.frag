in vec3 vNormal;
in vec3 vWorld;
in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform sampler2D uClouds;
uniform float uCloudOffset;
uniform float uCloudAlpha;
void main()
{
	vec3 n = normalize(vNormal);
	float u = atan(n.y, n.x) / (2.0 * PI) + 0.5 + uCloudOffset;
	float v = 0.5 - asin(clamp(n.z, -1.0, 1.0)) / PI;
	float u2 = fract(u + 0.5) - 0.5;
	vec2 dx = vec2(dFdx(u), dFdx(v)), dy = vec2(dFdy(u), dFdy(v));
	vec2 dx2 = vec2(dFdx(u2), dFdx(v)), dy2 = vec2(dFdy(u2), dFdy(v));
	if (abs(dx2.x) + abs(dy2.x) < abs(dx.x) + abs(dy.x)) { dx = dx2; dy = dy2; }
	float c = textureGrad(uClouds, vec2(u, v), dx, dy).r;
	c = smoothstep(0.08, 0.9, c);
	vec3 L = uSunDir;
	float NdL = dot(n, L);
	vec3 sunCol = SunTransmittance(n * (R_PLANET + 6000.0), L) * uSunIntensity;
	vec3 col = vec3(0.95) * sunCol * (max(NdL, 0.0) * 0.30 + 0.015 * clamp(NdL + 0.25, 0.0, 1.0));
	oColor = vec4(col, c * uCloudAlpha);
	oDist = 0.0;
	gl_FragDepth = LogDepthFrag(vFlogz);
}
