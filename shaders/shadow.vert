// Depth-only pass for the sun shadow map around the focused vehicle.
layout(location = 0) in vec3 aPos;
uniform mat4 uLightVP;
uniform mat4 uModel;
void main() { gl_Position = uLightVP * (uModel * vec4(aPos, 1.0)); }
