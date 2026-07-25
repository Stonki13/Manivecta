#version 450

layout(set = 0, binding = 0) uniform Globals {
    mat4 viewProj;
    mat4 invViewProj;
    vec4 cameraPos;
    vec4 sunDir;
    mat4 lightViewProj;
} g;

layout(location = 0) in vec3 inPosition;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inRow0;
layout(location = 3) in vec4 inRow1;
layout(location = 4) in vec4 inRow2;
layout(location = 5) in vec4 inColor;

void main() {
    vec3 world = vec3(dot(inRow0, vec4(inPosition, 1.0)),
                      dot(inRow1, vec4(inPosition, 1.0)),
                      dot(inRow2, vec4(inPosition, 1.0)));
    gl_Position = g.lightViewProj * vec4(world, 1.0);
}