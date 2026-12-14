in vec2 vUV;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform mat4 uInvViewProj;
uniform float uTheta;      // Earth rotation angle: ECEF -> ECI
uniform sampler2D uStars;
uniform float uStarIntensity;
void main()
{
	vec4 p = uInvViewProj * vec4(vUV * 2.0 - 1.0, 1.0, 1.0);
	vec3 d = normalize(p.xyz / p.w);
	float c = cos(uTheta), s = sin(uTheta);
	vec3 e = vec3(c * d.x - s * d.y, s * d.x + c * d.y, d.z);    // inertial (equatorial) direction
	float u = atan(e.y, e.x) / (2.0 * PI) + 0.5;
	float v = 0.5 - asin(clamp(e.z, -1.0, 1.0)) / PI;
	vec3 col = SrgbToLinear(textureLod(uStars, vec2(u, v), 0.0).rgb);
	oColor = vec4(col * uStarIntensity, 1.0);
	oDist = 1e20;
}
