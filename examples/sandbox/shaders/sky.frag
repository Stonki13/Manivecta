#version 450

layout(set = 0, binding = 0) uniform Globals {
    mat4 viewProj;
    mat4 invViewProj;
    vec4 cameraPos;
    vec4 sunDir;
    mat4 lightViewProj;
} g;

layout(location = 0) in vec2 vNdc;
layout(location = 0) out vec4 outColor;

vec3 acesToneMap(vec3 x) {
    float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

void main() {
    vec4 far = g.invViewProj * vec4(vNdc, 1.0, 1.0);
    vec3 ray = normalize(far.xyz / far.w - g.cameraPos.xyz);
    float up = ray.y;

    // Natural blue gradient: deep zenith to warm pale horizon.
    vec3 zenith = vec3(0.13, 0.31, 0.64);
    vec3 mid = vec3(0.39, 0.59, 0.86);
    vec3 horizon = vec3(0.84, 0.89, 0.93);
    float t = clamp(up, 0.0, 1.0);
    vec3 sky = mix(horizon, mid, smoothstep(0.0, 0.18, t));
    sky = mix(sky, zenith, smoothstep(0.18, 0.85, t));

    // Sun disc with a soft halo.
    float sunDot = dot(ray, normalize(g.sunDir.xyz));
    float disc = smoothstep(0.9996, 0.99985, sunDot);
    float halo = pow(clamp(sunDot, 0.0, 1.0), 350.0) * 0.55 +
                 pow(clamp(sunDot, 0.0, 1.0), 24.0) * 0.10;
    vec3 sunColor = vec3(1.0, 0.965, 0.88);
    sky += sunColor * (disc * 6.0 + halo);

    // Below the horizon: gentle ground haze.
    vec3 haze = vec3(0.72, 0.77, 0.78);
    float below = smoothstep(0.0, -0.35, up);
    sky = mix(sky, haze, below);

    // Match the mesh pipeline: tone map + gamma.
    sky = acesToneMap(sky * 1.15);
    sky = pow(sky, vec3(1.0 / 2.2));

    outColor = vec4(sky, 1.0);
}