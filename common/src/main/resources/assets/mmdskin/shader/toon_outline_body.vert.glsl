#version 330 core
layout(location = 0) in vec3 Position;
layout(location = 1) in vec3 Normal;
layout(location = 2) in vec2 UV0;
uniform mat4 ProjMat, ModelViewMat;
uniform float OutlineWidth, MaterialOutlineScale;
uniform vec2 ViewportSize;
out vec2 texCoord0;
out vec3 viewNormal;
out vec3 viewPos;
out float outlineCoverage;
void main() {
    vec3 n = normalize(transpose(inverse(mat3(ModelViewMat))) * Normal);
    vec4 pos = ModelViewMat * vec4(Position, 1.0);
    vec4 clip = ProjMat * pos;
    vec2 direction = (ProjMat * vec4(n, 0.0)).xy * ViewportSize;
    float len = length(direction);
    float pixels = clamp(OutlineWidth * 500.0, 0.0, 6.0) * MaterialOutlineScale;
    // Orthographic previews use a large GUI depth unrelated to viewing distance.
    float fade = abs(ProjMat[3][3]) > 0.5 ? 1.0 : 1.0 - smoothstep(20.0, 40.0, -pos.z);
    float requested = pixels * fade;
    // A subpixel hull is intermittently missed by the pixel sample. Preserve its
    // ink coverage with a continuous raster footprint instead of dropping segments.
    float footprint = max(requested, 1.25);
    outlineCoverage = requested / footprint;
    if (len > 1e-6) clip.xy += direction / len * (2.0 * footprint / max(ViewportSize, vec2(1.0))) * clip.w;
    // The inverted hull already lies behind the visible surface. A constant NDC
    // depth bias grows with camera distance and erases thin hair/cloth contours.
    gl_Position = clip;
    texCoord0 = UV0;
    viewNormal = n;
    viewPos = pos.xyz;
}
