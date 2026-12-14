in vec2 vUV;
out vec4 oColor;
uniform sampler2D uSrc;
uniform vec2 uTexel;
void main()
{
	vec3 c = vec3(0.0);
	c += texture(uSrc, vUV + uTexel * vec2(-2, 0)).rgb;
	c += texture(uSrc, vUV + uTexel * vec2(2, 0)).rgb;
	c += texture(uSrc, vUV + uTexel * vec2(0, -2)).rgb;
	c += texture(uSrc, vUV + uTexel * vec2(0, 2)).rgb;
	c += texture(uSrc, vUV + uTexel * vec2(-1, -1)).rgb * 2.0;
	c += texture(uSrc, vUV + uTexel * vec2(1, -1)).rgb * 2.0;
	c += texture(uSrc, vUV + uTexel * vec2(-1, 1)).rgb * 2.0;
	c += texture(uSrc, vUV + uTexel * vec2(1, 1)).rgb * 2.0;
	oColor = vec4(c / 12.0, 1.0);
}
