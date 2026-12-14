in vec2 vUV;
out vec4 oColor;
uniform sampler2D uScene;
uniform sampler2D uBloom;
uniform float uExposure;
uniform float uBloomStrength;
vec3 Aces(vec3 x)
{
	const float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
	return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}
void main()
{
	vec3 c = texture(uScene, vUV).rgb + texture(uBloom, vUV).rgb * uBloomStrength;
	if (any(isnan(c)) || any(isinf(c))) c = vec3(0.0);
	c = Aces(c * uExposure);
	vec2 q = vUV - 0.5;
	c *= 1.0 - dot(q, q) * 0.35;                 // vignette
	c += (Hash12(gl_FragCoord.xy) - 0.5) / 255.0; // dither
	oColor = vec4(pow(c, vec3(1.0 / 2.2)), 1.0);
}
