in vec3 vWorld;
in vec3 vNormal;
in vec2 vUV;
in vec4 vCol;
in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform sampler2D uImagery, uNight, uSpec, uWater;
void main()
{
	vec3 N = normalize(vNormal);
	vec3 L = uSunDir;
	vec3 V = normalize(-vWorld);
	vec4 img = texture(uImagery, vUV);
	vec3 albedo = img.rgb;
	float valid = img.a;   // feathered no-data mask baked at load time
	if (valid * vCol.x < 0.01) discard;
	// open water: replace the mosaic's ocean with the globe's ocean tone (same as the Earth shader)
	float deep = texture(uWater, vUV).r;
	albedo = mix(albedo, vec3(0.013, 0.044, 0.178), deep);
	float water = max(texture(uSpec, vCol.yz).r * 0.5, deep);
	vec3 up = normalize(vWorld - uEarthCenter);
	vec3 sunCol = SunTransmittance(vWorld - uEarthCenter, L) * uSunIntensity;
	float NdL = dot(up, L);
	// aerial photos already contain shading: use a softened lambert so they are not shaded twice
	vec3 col = albedo / PI * sunCol * (0.35 + 0.65 * max(dot(N, L), 0.0)) * smoothstep(-0.05, 0.12, NdL);
	col += Shade(albedo, 0.16, 0.0, up, V, L, sunCol) * water * 0.6;
	col += albedo * sunCol * 0.015 * clamp(NdL + 0.3, 0.0, 1.0);
	vec3 lights = texture(uNight, vCol.yz).rgb;
	col += lights * lights * (1.0 - smoothstep(-0.12, 0.08, NdL)) * 0.9;
	oColor = vec4(col, vCol.x * valid);
	oDist = length(vWorld);
	gl_FragDepth = LogDepthFrag(vFlogz);
}
