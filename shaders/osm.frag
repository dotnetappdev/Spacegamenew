// OpenStreetMap surface detail: procedural asphalt, runway / taxiway markings, concrete, facades and roofs.
in vec3 vWorld;
in vec3 vNormal;
in vec2 vUV;
in vec4 vCol;
in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform vec3 uSunCol;
uniform vec3 uAmbient;
uniform float uNightLights; // 0 by day, 1 at night

float Stripe(float x, float c, float w) { return 1.0 - smoothstep(w * 0.5 - 0.04, w * 0.5 + 0.04, abs(x - c)); }
float Fbm(vec2 p) { return Noise2(p) * 0.5 + Noise2(p * 2.1) * 0.3 + Noise2(p * 4.3) * 0.2; }

void main()
{
	int mat = int(vCol.a * 10.0 + 0.5);
	vec3 N = normalize(vNormal);
	vec3 V = normalize(-vWorld);
	vec3 albedo;
	float rough = 0.85, metal = 0.0;
	vec3 emit = vec3(0.0);
	vec2 uv = vUV;
	float dist = length(vWorld);
	float fine = clamp(1.0 - dist / 3000.0, 0.0, 1.0); // fade markings out with distance (aliasing)
	if (mat == 0) // road: u = across (m from centre), v = along (m)
	{
		float w = vCol.x;
		albedo = vec3(0.075, 0.075, 0.08) * (0.8 + 0.4 * Fbm(uv * vec2(1.2, 0.4)));
		albedo *= 1.0 + 0.35 * smoothstep(0.35, 0.0, abs(abs(uv.x) - w * 0.25)); // lighter wheel tracks
		float m = 0.0;
		vec3 mc = vec3(0.75);
		if (w >= 6.5)
		{
			float y = max(Stripe(uv.x, 0.12, 0.12), Stripe(uv.x, -0.12, 0.12));
			albedo = mix(albedo, vec3(0.55, 0.42, 0.08), y * fine);
			m = Stripe(abs(uv.x), w * 0.5 - 0.35, 0.15);
		}
		else m = Stripe(uv.x, 0.0, 0.12) * step(0.5, fract(uv.y / 9.0));
		albedo = mix(albedo, mc, m * fine);
	}
	else if (mat == 1) // runway: concrete slabs, centreline, edge lines, threshold piano keys, rubber
	{
		float w = vCol.x, L = vCol.y;
		float slab = max(Stripe(fract(uv.x / 7.5 + 0.5) * 7.5, 0.0, 0.08), Stripe(fract(uv.y / 7.5) * 7.5, 0.0, 0.08));
		albedo = vec3(0.30, 0.30, 0.29) * (0.85 + 0.3 * Fbm(uv * 0.15)) * (1.0 - 0.35 * slab * fine);
		float e = min(uv.y, L - uv.y); // distance from the nearest end
		float rubber = smoothstep(150.0, 400.0, e) * (1.0 - smoothstep(700.0, 1200.0, e)) * smoothstep(w * 0.35, 3.0, abs(uv.x));
		albedo *= 1.0 - 0.7 * rubber * (0.6 + 0.4 * Noise2(uv * vec2(0.6, 0.05)));
		float m = Stripe(uv.x, 0.0, 0.9) * step(0.4, fract(uv.y / 60.0));         // centreline 36 m dash / 24 m gap
		m = max(m, Stripe(abs(uv.x), w * 0.5 - 1.5, 0.9));                         // edge stripes
		float keys = step(6.0, e) * step(e, 36.0) * step(abs(uv.x), w * 0.5 - 3.0) * step(0.5, fract(uv.x / 3.6 + 0.25));
		keys *= step(1.8, abs(uv.x));
		m = max(m, keys);
		m = max(m, step(abs(e - 3.0), 1.0) * step(abs(uv.x), w * 0.5 - 1.0));      // threshold bar
		float tdz = step(150.0, e) * step(e, 900.0) * step(0.55, fract(e / 150.0)) * (Stripe(abs(uv.x), w * 0.22, 1.8) + Stripe(abs(uv.x), w * 0.22 + 3.0, 1.8));
		m = max(m, tdz);
		float aim = step(300.0, e) * step(e, 345.0) * Stripe(abs(uv.x), w * 0.2, 9.0);
		m = max(m, aim);
		albedo = mix(albedo, vec3(0.82), clamp(m, 0.0, 1.0) * mix(0.5, 1.0, fine));
		rough = 0.8;
	}
	else if (mat == 2) // taxiway: asphalt, yellow centreline, double yellow edges
	{
		float w = vCol.x;
		albedo = vec3(0.09, 0.09, 0.095) * (0.85 + 0.3 * Fbm(uv * 0.3));
		float m = max(Stripe(uv.x, 0.0, 0.18), max(Stripe(abs(uv.x), w * 0.5 - 0.5, 0.15), Stripe(abs(uv.x), w * 0.5 - 0.8, 0.15)));
		albedo = mix(albedo, vec3(0.6, 0.45, 0.05), m * fine);
	}
	else if (mat == 3) // concrete apron / pad
	{
		vec2 g = fract(uv / 6.0) * 6.0;
		float joint = max(Stripe(g.x, 0.0, 0.06), Stripe(g.y, 0.0, 0.06)) * fine;
		albedo = vec3(0.36, 0.355, 0.34) * (0.8 + 0.35 * Fbm(uv * 0.08)) * (1.0 - 0.4 * joint);
		albedo *= 1.0 - 0.25 * smoothstep(0.6, 0.9, Noise2(uv * 0.05)); // stains
		rough = 0.8;
	}
	else if (mat == 4) // asphalt parking with bay stripes
	{
		albedo = vec3(0.07, 0.07, 0.075) * (0.85 + 0.3 * Fbm(uv * 0.2));
		float s = Stripe(fract(uv.x / 2.7) * 2.7, 1.35, 0.12) * step(0.35, fract(uv.y / 13.0)) * fine;
		albedo = mix(albedo, vec3(0.7), s);
	}
	else if (mat == 5) // facade: u = metres along the wall, v = metres above ground
	{
		float H = vCol.x, var = vCol.y;
		vec3 base = mix(vec3(0.62, 0.6, 0.55), vec3(0.75, 0.75, 0.73), var);
		if (var > 0.7) base = vec3(0.5, 0.52, 0.55);
		albedo = base * (0.9 + 0.15 * Fbm(uv * vec2(0.3, 0.5)));
		if (H > 30.0)
		{
			// tall industrial hall: vertical siding panels
			float p = Stripe(fract(uv.x / 1.2) * 1.2, 0.0, 0.05) * fine;
			albedo *= 1.0 - 0.25 * p;
			albedo *= 0.85 + 0.15 * smoothstep(0.0, H, uv.y);
		}
		else
		{
			vec2 cell = vec2(fract(uv.x / 3.2), fract((uv.y - 0.6) / 3.6));
			float floorIdx = floor((uv.y - 0.6) / 3.6);
			float win = step(0.2, cell.x) * step(cell.x, 0.8) * step(0.3, cell.y) * step(cell.y, 0.78) * step(0.0, floorIdx) * step(uv.y, H - 0.8);
			vec3 glass = vec3(0.025, 0.035, 0.05);
			albedo = mix(albedo, glass, win * fine);
			rough = mix(rough, 0.08, win * fine);
			float lit = step(0.55, Hash12(floor(vec2(uv.x / 3.2, floorIdx)) + var * 37.0));
			emit = vec3(1.0, 0.75, 0.45) * 0.6 * win * lit * uNightLights;
		}
		// dark base and roof edge
		albedo *= 1.0 - 0.3 * (1.0 - smoothstep(0.0, 0.8, uv.y));
	}
	else // roof
	{
		float var = vCol.y;
		albedo = mix(vec3(0.42, 0.42, 0.4), vec3(0.6, 0.6, 0.58), var) * (0.8 + 0.3 * Fbm(uv * 0.25));
		rough = 0.9;
	}
	vec3 col = Shade(albedo, rough, metal, N, V, uSunDir, uSunCol * SunShadow(vWorld, N));
	vec3 up = normalize(vWorld - uEarthCenter);
	col += albedo * uAmbient * (0.6 + 0.4 * dot(N, up));
	col += emit;
	oColor = vec4(col, 1.0);
	oDist = dist;
	gl_FragDepth = LogDepthFrag(vFlogz);
}
