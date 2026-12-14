in vec2 vUV;
out vec4 oColor;
uniform sampler2D uSrc;
uniform vec2 uTexel;
void main()
{
	vec3 c = texture(uSrc, vUV).rgb * 4.0;
	c += texture(uSrc, vUV + uTexel * vec2(-1, -1)).rgb;
	c += texture(uSrc, vUV + uTexel * vec2(1, -1)).rgb;
	c += texture(uSrc, vUV + uTexel * vec2(-1, 1)).rgb;
	c += texture(uSrc, vUV + uTexel * vec2(1, 1)).rgb;
	oColor = vec4(min(c / 8.0, vec3(5e4)), 1.0);
}
