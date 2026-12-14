// Single-scattering atmosphere (Rayleigh + Mie) applied over the HDR scene: sky, limb glow and aerial perspective.
in vec2 vUV;
out vec4 oColor;
uniform sampler2D uScene;
uniform sampler2D uDist;
uniform mat4 uInvViewProj;
uniform int uDebug;
const int STEPS = 20;

vec2 RaySphere(vec3 o, vec3 d, float r)
{
	float b = dot(o, d);
	float c = dot(o, o) - r * r;
	float disc = b * b - c;
	if (disc < 0.0) return vec2(1e30, -1e30);
	float s = sqrt(disc);
	return vec2(-b - s, -b + s);
}

void main()
{
	vec3 scene = texture(uScene, vUV).rgb;
	if (any(isnan(scene)) || any(isinf(scene))) scene = vec3(0.0);
	float dist = texture(uDist, vUV).r;
	vec4 p = uInvViewProj * vec4(vUV * 2.0 - 1.0, 1.0, 1.0);
	vec3 dir = normalize(p.xyz / p.w);
	vec3 o = -uEarthCenter;                  // camera position relative to Earth centre
	vec3 L = uSunDir;
	bool sky = dist > 1e19 || dist <= 0.0;
	vec2 ta = RaySphere(o, dir, R_ATMOS);
	vec2 tp = RaySphere(o, dir, R_PLANET);
	bool hitsPlanet = tp.x > 0.0 && tp.x < 1e29;
	vec3 result = scene;
	if (ta.x < ta.y && ta.y > 0.0)
	{
		float t0 = max(ta.x, 0.0);
		float t1 = ta.y;
		if (hitsPlanet) t1 = min(t1, tp.x);
		if (!sky) t1 = min(t1, dist);
		if (t1 > t0)
		{
			float mu = dot(dir, L);
			float phaseR = 3.0 / (16.0 * PI) * (1.0 + mu * mu);
			const float g = 0.76;
			float phaseM = 3.0 / (8.0 * PI) * ((1.0 - g * g) * (1.0 + mu * mu)) / ((2.0 + g * g) * pow(1.0 + g * g - 2.0 * g * mu, 1.5));
			float odR = 0.0, odM = 0.0;
			vec3 sumR = vec3(0.0), sumM = vec3(0.0);
			float prevT = t0;
			for (int i = 0; i < STEPS; ++i)
			{
				float f = (float(i) + 0.5) / float(STEPS);
				float t = t0 + (t1 - t0) * f * f;            // denser near the camera
				float tn = t0 + (t1 - t0) * pow((float(i) + 1.0) / float(STEPS), 2.0);
				float tp0 = t0 + (t1 - t0) * pow(float(i) / float(STEPS), 2.0);
				float ds = tn - tp0;
				vec3 x = o + dir * t;
				float r = length(x);
				float h = max(r - R_PLANET, 0.0);
				float dR = exp(-h / H_R) * ds;
				float dM = exp(-h / H_M) * ds;
				odR += dR * 0.5; odM += dM * 0.5;
				float cosZ = dot(x / r, L);
				float lR = H_R * Chapman(R_PLANET / H_R, h / H_R, cosZ);
				float lM = H_M * Chapman(R_PLANET / H_M, h / H_M, cosZ);
				vec3 T = exp(-(BETA_R * (odR + lR) + BETA_M * 1.1 * (odM + lM)));
				sumR += T * dR;
				sumM += T * dM;
				odR += dR * 0.5; odM += dM * 0.5;
				prevT = t;
			}
			vec3 inscatter = uSunIntensity * (sumR * BETA_R * phaseR + sumM * BETA_M * phaseM);
			vec3 Tview = exp(-(BETA_R * odR + BETA_M * 1.1 * odM));
			result = scene * Tview + inscatter;
			if (sky && !hitsPlanet && mu > 0.99996) result += vec3(4000.0) * Tview * smoothstep(0.99996, 0.99999, mu);
		}
	}
	else if (sky && dot(dir, L) > 0.99996)
	{
		result += vec3(4000.0) * smoothstep(0.99996, 0.99999, dot(dir, L));
	}
	// guard the HDR chain: one inf/NaN pixel would smear through bloom
	if (any(isnan(result)) || any(isinf(result))) result = vec3(0.0);
	result = min(result, vec3(30000.0));
	if (uDebug == 1) result = scene;
	if (uDebug == 2) result = vec3(fract(dist / 1000.0), fract(dist / 100000.0), sky ? 1.0 : 0.0);
	oColor = vec4(result, 1.0);
}
