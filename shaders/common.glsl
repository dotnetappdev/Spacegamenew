// ---- shared by every shader (prepended after #version) ----
const float PI = 3.14159265359;
const float R_PLANET = 6371000.0;
const float R_ATMOS = 6471000.0;
const vec3 BETA_R = vec3(5.8e-6, 13.5e-6, 33.1e-6);
const float BETA_M = 21e-6;
const float H_R = 8000.0;
const float H_M = 1200.0;

uniform float uLogDepthF;   // 2 / log2(far + 1)
uniform vec3 uSunDir;       // unit, world (ECEF axes)
uniform vec3 uEarthCenter;  // camera-relative
uniform float uSunIntensity;
uniform float uDepthBias;   // log-depth priority (terrain detail levels, objects drawn on terrain)

// every fragment shader writes gl_FragDepth (logarithmic); keep clip z neutral so huge triangles are only clipped at w = 0
vec4 LogDepthClip(vec4 clip) { clip.z = 0.0; return clip; }
float LogDepthFrag(float flogz) { return log2(flogz) * uLogDepthF * 0.5 - uDepthBias; }

// Schuler's analytic Chapman function: relative optical depth along a ray to the top of the atmosphere
float Chapman(float X, float h, float cosZ)
{
	float c = sqrt(X + h);
	if (cosZ >= 0.0) return c / (c * cosZ + 1.0) * exp(-h);
	float x0 = sqrt(1.0 - cosZ * cosZ) * (X + h);
	float c0 = sqrt(x0);
	return 2.0 * c0 * exp(X - x0) - c / (1.0 - c * cosZ) * exp(-h);
}

/** Sun light transmittance at a point p (relative to Earth centre). */
vec3 SunTransmittance(vec3 p, vec3 sunDir)
{
	float r = length(p);
	float alt = max(r - R_PLANET, 0.0);
	float cosZ = dot(p / r, sunDir);
	float odR = H_R * Chapman(R_PLANET / H_R, alt / H_R, cosZ);
	float odM = H_M * Chapman(R_PLANET / H_M, alt / H_M, cosZ);
	return exp(-(BETA_R * odR + BETA_M * 1.1 * odM));
}

vec3 SrgbToLinear(vec3 c) { return pow(c, vec3(2.2)); }
float Hash12(vec2 p) { vec3 p3 = fract(vec3(p.xyx) * 0.1031); p3 += dot(p3, p3.yzx + 33.33); return fract((p3.x + p3.y) * p3.z); }
float Noise2(vec2 p)
{
	vec2 i = floor(p), f = fract(p);
	vec2 u = f * f * (3.0 - 2.0 * f);
	return mix(mix(Hash12(i), Hash12(i + vec2(1, 0)), u.x), mix(Hash12(i + vec2(0, 1)), Hash12(i + vec2(1, 1)), u.x), u.y);
}

/** GGX specular + Lambert diffuse for a directional light. */
vec3 Shade(vec3 albedo, float rough, float metal, vec3 N, vec3 V, vec3 L, vec3 lightCol)
{
	vec3 H = normalize(V + L);
	float NdL = max(dot(N, L), 0.0), NdV = max(dot(N, V), 1e-3), NdH = max(dot(N, H), 0.0), VdH = max(dot(V, H), 0.0);
	float a = max(rough * rough, 0.02), a2 = a * a;   // floor keeps highlights inside half-float range
	float d = NdH * NdH * (a2 - 1.0) + 1.0;
	float D = a2 / (PI * d * d);
	float k = (rough + 1.0) * (rough + 1.0) / 8.0;
	float G = (NdL / (NdL * (1.0 - k) + k)) * (NdV / (NdV * (1.0 - k) + k));
	vec3 F0 = mix(vec3(0.04), albedo, metal);
	vec3 F = F0 + (1.0 - F0) * pow(1.0 - VdH, 5.0);
	vec3 spec = D * G * F / max(4.0 * NdL * NdV, 1e-3);
	vec3 kd = (1.0 - F) * (1.0 - metal);
	return (kd * albedo / PI + spec) * lightCol * NdL;
}

// ---- sun shadow map (orthographic, centred on the focused vehicle) ----
uniform sampler2DShadow uShadowMap;
uniform mat4 uShadowVP;
uniform float uShadowOn;
float SunShadow(vec3 worldRel, vec3 N)
{
	if (uShadowOn < 0.5) return 1.0;
	vec4 sc = uShadowVP * vec4(worldRel + N * 0.08, 1.0);
	vec3 p = sc.xyz / sc.w * 0.5 + 0.5;
	if (p.x <= 0.0 || p.x >= 1.0 || p.y <= 0.0 || p.y >= 1.0 || p.z >= 1.0) return 1.0;
	vec2 texel = 1.0 / vec2(textureSize(uShadowMap, 0));
	float s = 0.0;
	for (int y = -1; y <= 1; ++y)
		for (int x = -1; x <= 1; ++x)
			s += texture(uShadowMap, vec3(p.xy + vec2(x, y) * texel * 1.5, p.z - 0.0008));
	return s / 9.0;
}
