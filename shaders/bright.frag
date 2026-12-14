in vec2 vUV;
out vec4 oColor;
uniform sampler2D uSrc;
uniform float uThreshold;
void main()
{
	vec3 c = texture(uSrc, vUV).rgb;
	if (any(isnan(c)) || any(isinf(c))) c = vec3(0.0);
	c = min(c, vec3(2000.0));
	float l = max(c.r, max(c.g, c.b));
	oColor = vec4(c * smoothstep(uThreshold, uThreshold * 2.0, l), 1.0);
}
