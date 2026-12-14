in vec3 vWorld;
in vec3 vNormal;
in vec2 vUV;
in vec4 vCol;
in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform sampler2D uImagery, uNight, uSpec, uWater;
uniform vec2 uTexSize;
uniform float uLightsScale;
void main()
{
	vec3 N = normalize(vNormal);
	vec3 L = uSunDir;
	vec3 V = normalize(-vWorld);
	vec4 img = texture(uImagery, vUV);
	// aerial photos are exposed bright; bring them to physical albedo
	vec3 albedo = img.rgb * 0.62;
	// close-range detail: fine grain where the imagery is magnified (fades out once a texel is smaller than a pixel)
	vec2 texel = vUV * uTexSize;
	float mag = 1.0 - clamp(length(fwidth(texel)) * 1.5, 0.0, 1.0);
	if (mag > 0.0)
	{
		float n = Noise2(texel * 2.0) * 0.5 + Noise2(texel * 7.3) * 0.3 + Noise2(texel * 23.0) * 0.2;
		albedo *= mix(1.0, 0.78 + 0.44 * n, mag);
	}
	float valid = img.a;   // feathered no-data mask baked at load time
	if (valid * vCol.x < 0.01) discard;
	// open water: replace the mosaic's ocean with the globe's ocean tone (same as the Earth shader)
	float deep = texture(uWater, vUV).r;
	albedo = mix(albedo, vec3(0.013, 0.044, 0.178), deep);
	float water = max(texture(uSpec, vCol.yz).r * 0.5, deep);
	vec3 up = normalize(vWorld - uEarthCenter);
	vec3 sunCol = SunTransmittance(vWorld - uEarthCenter, L) * uSunIntensity;
	float shadow = SunShadow(vWorld, N);
	float NdL = dot(up, L);
	// aerial photos already contain shading: use a softened lambert so they are not shaded twice
	vec3 col = albedo / PI * sunCol * (0.35 + 0.65 * max(dot(N, L), 0.0)) * smoothstep(-0.05, 0.12, NdL) * mix(0.28, 1.0, shadow);
	col += Shade(albedo, 0.16, 0.0, up, V, L, sunCol) * water * 0.6 * shadow;
	col += albedo * sunCol * 0.015 * clamp(NdL + 0.3, 0.0, 1.0);
	vec3 lights = texture(uNight, vCol.yz).rgb;
	float nightW = 1.0 - smoothstep(-0.12, 0.08, NdL);
	col += lights * lights * nightW * 0.9 * uLightsScale;
	// moon/starlight so the ground never goes fully black
	col += albedo * vec3(0.010, 0.012, 0.018) * nightW;
	oColor = vec4(col, vCol.x * valid);
	oDist = length(vWorld);
	gl_FragDepth = LogDepthFrag(vFlogz);
}
