#version 450

layout(set = 0, binding = 0) uniform Globals {
    mat4 viewProj;
    mat4 invViewProj;
    vec4 cameraPos;
    vec4 sunDir;
    mat4 lightViewProj;
} g;

layout(set = 0, binding = 1) uniform sampler2DShadow shadowMap;

layout(location = 0) in vec3 vNormal;
layout(location = 1) in vec3 vWorldPos;
layout(location = 2) in vec4 vColor;
layout(location = 3) in vec4 vLightPos;
layout(location = 0) out vec4 outColor;

// ACES filmic tone mapping (fitted curve by Stephen Hill).
vec3 acesToneMap(vec3 x) {
    float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

// Percentage-closer filtering with a 3x3 Poisson-ish kernel.
float shadowFactor(vec4 lightPos) {
    vec3 proj = lightPos.xyz / lightPos.w;
    proj.xy = proj.xy * 0.5 + 0.5;
    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 ||
        proj.y < 0.0 || proj.y > 1.0)
        return 1.0;
    // Depth bias to fight acne on grazing surfaces.
    float bias = max(0.001 * (1.0 - dot(normalize(vNormal), normalize(g.sunDir.xyz))), 0.0003);
    float shadow = 0.0;
    vec2 texel = 1.0 / vec2(2048.0);
    // 4-tap rotated grid for soft penumbrae.
    vec2 offsets[4] = vec2[](
        vec2(-0.5, -0.5), vec2(0.5, -0.5),
        vec2(-0.5,  0.5), vec2(0.5,  0.5));
    for (int i = 0; i < 4; ++i)
        shadow += texture(shadowMap, vec3(proj.xy + offsets[i] * texel, proj.z - bias));
    return shadow * 0.25;
}

void main() {
    vec3 n = normalize(vNormal);
    vec3 sun = normalize(g.sunDir.xyz);
    vec3 view = normalize(g.cameraPos.xyz - vWorldPos);
    vec3 albedo = vColor.rgb;

    if (vColor.w > 1.5) {
        // Ground: two-scale grid with radial fade from the camera.
        vec2 cell = abs(fract(vWorldPos.xz) - 0.5);
        float lineNear = 1.0 - smoothstep(0.46, 0.5, max(cell.x, cell.y));
        vec2 cell5 = abs(fract(vWorldPos.xz * 0.2) - 0.5);
        float line5 = 1.0 - smoothstep(0.475, 0.5, max(cell5.x, cell5.y));
        float dist = length(vWorldPos.xz - g.cameraPos.xz);
        float fade = exp(-dist * 0.018);
        float grid = max(lineNear * 0.45, line5 * 0.7) * fade;
        // Subtle radial darkening toward the edges for depth.
        float radial = exp(-dist * 0.008);
        albedo = mix(albedo * (0.85 + 0.15 * radial), albedo * 0.68, grid);
    }

    // Shadow.
    float shadow = shadowFactor(vLightPos);

    // Hemisphere ambient: sky blue from above, warm ground bounce from below.
    float hemi = n.y * 0.5 + 0.5;
    vec3 skyAmbient = vec3(0.36, 0.44, 0.56);
    vec3 groundAmbient = vec3(0.22, 0.19, 0.16);
    vec3 ambient = mix(groundAmbient, skyAmbient, hemi) * 0.55;

    // Diffuse (NdotL).
    float ndl = max(dot(n, sun), 0.0);

    // Blinn-Phong specular.
    vec3 halfVec = normalize(sun + view);
    float ndh = max(dot(n, halfVec), 0.0);
    float spec = pow(ndh, 64.0) * 0.35;
    // Ground gets less specular to avoid hot spots on the grid.
    if (vColor.w > 1.5) spec *= 0.15;

    // Fresnel rim for edge definition.
    float rim = pow(1.0 - max(dot(n, view), 0.0), 3.5) * 0.12;

    // Combine: shadowed areas keep ambient only.
    vec3 sunColor = vec3(1.0, 0.96, 0.88);
    vec3 lit = albedo * ambient +
               (albedo * ndl * 0.82 + spec * sunColor) * shadow * sunColor +
               vec3(rim) * shadow;

    // Distance haze toward the sky horizon color.
    float dist = length(vWorldPos - g.cameraPos.xyz);
    vec3 hazeColor = vec3(0.78, 0.84, 0.90);
    float haze = 1.0 - exp(-dist * 0.005);
    lit = mix(lit, hazeColor, haze);

    // ACES tone map + gamma.
    lit = acesToneMap(lit * 1.15);
    lit = pow(lit, vec3(1.0 / 2.2));

    outColor = vec4(lit, 1.0);
}