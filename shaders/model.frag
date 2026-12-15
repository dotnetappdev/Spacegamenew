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
uniform vec4 uBaseColor;   // glTF base colour factor (1 for procedural parts)
uniform float uRoughMul;
uniform int uUseAlbedo;
uniform int uUseMR;
uniform int uUseNormal;
uniform int uFlipV;
uniform sampler2D uAlbedo;
uniform sampler2D uMRMap;
uniform sampler2D uNormalMap;

// normal mapping without stored tangents (screen-space derivatives cotangent frame)
vec3 PerturbNormal(vec3 N, vec3 p, vec2 uv, vec3 mapN)
{
	vec3 dp1 = dFdx(p), dp2 = dFdy(p);
	vec2 duv1 = dFdx(uv), duv2 = dFdy(uv);
	vec3 dp2perp = cross(dp2, N), dp1perp = cross(N, dp1);
	vec3 T = dp2perp * duv1.x + dp1perp * duv2.x;
	vec3 B = dp2perp * duv1.y + dp1perp * duv2.y;
	float invmax = inversesqrt(max(max(dot(T, T), dot(B, B)), 1e-20));
	vec3 n = normalize(mat3(T * invmax, B * invmax, N) * mapN);
	return all(equal(n, n)) ? n : N;
}
void main()
{
	vec3 N = normalize(vNormal);
	if (!gl_FrontFacing) N = -N;
	vec3 V = normalize(-vWorld);
	vec3 albedo = vCol.rgb * uBaseColor.rgb;
	float rough = vCol.a * uRoughMul;
	float metal = uMetal;
	if (uUseAlbedo != 0) albedo *= texture(uAlbedo, vUV).rgb;
	if (uUseMR != 0) { vec4 mr = texture(uMRMap, vUV); rough *= mr.g; metal *= mr.b; }
	if (uUseNormal != 0) N = PerturbNormal(N, vWorld, vUV, texture(uNormalMap, vUV).xyz * 2.0 - 1.0);
	// soot streaks towards the bottom of a flown booster
	float streak = Noise2(vec2(atan(vWorld.x, vWorld.y) * 0.0, 0.0) + vUV * vec2(40.0, 3.0));
	float sv = uFlipV != 0 ? 1.0 - vUV.y : vUV.y;
	albedo *= 1.0 - uSoot * smoothstep(0.2, 1.0, 1.0 - sv) * (0.55 + 0.35 * streak);
	vec3 col = Shade(albedo, clamp(rough, 0.05, 1.0), metal, N, V, uSunDir, uSunCol * SunShadow(vWorld, N));
	vec3 up = normalize(vWorld - uEarthCenter);
	col += albedo * uAmbient * (0.6 + 0.4 * dot(N, up));
	col += uEmissive;
	col += vec3(1.0, 0.35, 0.08) * uHeat * 6.0 * smoothstep(0.1, 0.9, dot(N, uHeatDir));
	oColor = vec4(col, 1.0);
	oDist = length(vWorld);
	gl_FragDepth = LogDepthFrag(vFlogz);
}
