in vec3 vWorld;
in vec3 vNormal;
in vec4 vCol;
in vec2 vUV;
in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform vec3 uSunCol;      // sun radiance at the object (after atmosphere)
uniform vec3 uAmbient;     // sky + earthshine ambient
uniform float uMetal;
uniform vec3 uEmissive;
uniform float uHeat;       // reentry glow 0..1
uniform vec3 uHeatDir;     // direction of travel (windward side glows)
uniform float uSoot;       // engine soot on boosters 0..1
void main()
{
	vec3 N = normalize(vNormal);
	if (!gl_FrontFacing) N = -N;
	vec3 V = normalize(-vWorld);
	vec3 albedo = vCol.rgb;
	// soot streaks towards the bottom of a flown booster
	float streak = Noise2(vec2(atan(vWorld.x, vWorld.y) * 0.0, 0.0) + vUV * vec2(40.0, 3.0));
	albedo *= 1.0 - uSoot * smoothstep(0.2, 1.0, 1.0 - vUV.y) * (0.55 + 0.35 * streak);
	vec3 col = Shade(albedo, clamp(vCol.a, 0.05, 1.0), uMetal, N, V, uSunDir, uSunCol * SunShadow(vWorld, N));
	vec3 up = normalize(vWorld - uEarthCenter);
	col += albedo * uAmbient * (0.6 + 0.4 * dot(N, up));
	col += uEmissive;
	col += vec3(1.0, 0.35, 0.08) * uHeat * 6.0 * smoothstep(0.1, 0.9, dot(N, uHeatDir));
	oColor = vec4(col, 1.0);
	oDist = length(vWorld);
	gl_FragDepth = LogDepthFrag(vFlogz);
}
