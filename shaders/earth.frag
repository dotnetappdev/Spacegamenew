in vec3 vNormal;
in vec3 vWorld;
in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform sampler2D uDay, uNight, uSpec, uNormalMap, uClouds;
uniform float uCloudShadow;
uniform float uCloudOffset;

vec4 SampleEq(sampler2D t, vec3 n, float uOff)
{
	float u = atan(n.y, n.x) / (2.0 * PI) + 0.5 + uOff;
	float v = 0.5 - asin(clamp(n.z, -1.0, 1.0)) / PI;
	// seam-safe derivatives (Tarini): pick the smaller of two u parameterisations
	float u2 = fract(u + 0.5) - 0.5;
	vec2 dx = vec2(dFdx(u), dFdx(v)), dy = vec2(dFdy(u), dFdy(v));
	vec2 dx2 = vec2(dFdx(u2), dFdx(v)), dy2 = vec2(dFdy(u2), dFdy(v));
	if (abs(dx2.x) + abs(dy2.x) < abs(dx.x) + abs(dy.x)) { dx = dx2; dy = dy2; }
	return textureGrad(t, vec2(u, v), dx, dy);
}

void main()
{
	vec3 n = normalize(vNormal);
	vec3 V = normalize(-vWorld);
	vec3 L = uSunDir;
	// tangent frame on the sphere for the normal map
	vec3 east = normalize(cross(vec3(0, 0, 1), n) + vec3(1e-6, 0, 0));
	vec3 north = cross(n, east);
	vec3 tn = SampleEq(uNormalMap, n, 0.0).xyz * 2.0 - 1.0;
	vec3 N = normalize(east * tn.x * 0.6 + north * tn.y * 0.6 + n * tn.z);

	vec3 day = SrgbToLinear(SampleEq(uDay, n, 0.0).rgb);
	vec3 lights = SrgbToLinear(SampleEq(uNight, n, 0.0).rgb);
	float water = SampleEq(uSpec, n, 0.0).r;
	float cloud = SampleEq(uClouds, n + L * 0.002, uCloudOffset).r * uCloudShadow;

	vec3 sunCol = SunTransmittance(n * R_PLANET, L) * uSunIntensity;
	float NdL = dot(n, L);
	vec3 col = Shade(day * (1.0 - 0.15 * water), mix(0.9, 0.18, water), 0.0, N, V, L, sunCol) * (1.0 - 0.65 * cloud);
	// sky ambient
	col += day * sunCol * 0.012 * clamp(NdL + 0.3, 0.0, 1.0);
	// city lights on the night side
	float night = 1.0 - smoothstep(-0.12, 0.08, NdL);
	col += lights * lights * night * 0.9 * (1.0 - 0.5 * cloud);
	oColor = vec4(col, 1.0);
	oDist = length(vWorld);
	gl_FragDepth = LogDepthFrag(vFlogz);
}
