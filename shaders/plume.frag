// Rocket exhaust: additive, procedural shock diamonds and flicker.
in vec3 vWorld;
in vec3 vNormal;
in vec4 vCol;
in vec2 vUV;
in float vFlogz;
layout(location = 0) out vec4 oColor;
layout(location = 1) out float oDist;
uniform vec3 uPlumeColor;
uniform vec3 uCoreColor;
uniform float uTime;
uniform float uIntensity;
uniform float uDiamonds;   // 0 = none
uniform float uVacuum;     // 0 sea level -> 1 vacuum
void main()
{
	float t = vUV.y;                 // 0 nozzle -> 1 tail
	vec3 N = normalize(vNormal);
	vec3 V = normalize(-vWorld);
	float rim = abs(dot(N, V));
	float flick = 0.85 + 0.15 * Noise2(vec2(uTime * 37.0, t * 9.0));
	float core = exp(-t * mix(6.0, 2.0, uVacuum)) ;
	float diamonds = uDiamonds * pow(max(0.0, sin(t * 28.0 - 1.2)), 6.0) * exp(-t * 4.0);
	float body = pow(rim, 1.5) * (1.0 - t) * flick;
	vec3 col = uPlumeColor * body + uCoreColor * (core * pow(rim, 3.0) + diamonds * 1.5);
	oColor = vec4(col * uIntensity, 1.0);
	oDist = 0.0;
	gl_FragDepth = LogDepthFrag(vFlogz);
}
