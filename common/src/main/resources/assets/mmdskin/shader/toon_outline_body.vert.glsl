#version 330 core
layout(location = 0) in vec3 Position;
layout(location = 1) in vec3 Normal;
layout(location = 2) in vec2 UV0;
uniform mat4 ProjMat, ModelViewMat;
uniform float OutlineWidth, MaterialOutlineScale;
uniform int SurfaceKind;
uniform sampler2D SurfaceAtlas;
uniform float HullWidth;
uniform int HasPanelHull;
uniform sampler2D PanelHull;
uniform vec2 ViewportSize;
out vec2 texCoord0;
out vec3 viewNormal;
out vec3 viewPos;
out float outlineCoverage;
uniform float ReflectionModelScale;
out float reflectionHeight;
void main() {
    vec3 n = normalize(transpose(inverse(mat3(ModelViewMat))) * Normal);
    vec4 pos = ModelViewMat * vec4(Position, 1.0);
    vec4 clip = toonHeadPerspective(Position, pos, ProjMat * pos);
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
    if (SurfaceKind != 0) {
        float width = textureLod(SurfaceAtlas, UV0, 0.0).a * HullWidth;
        vec3 offset = normalize(Normal)*width;
        if (HasPanelHull != 0) {
            int stride = textureSize(PanelHull,0).x;
            vec4 data = texelFetch(PanelHull,ivec2(gl_VertexID%stride,gl_VertexID/stride),0);
            offset = normalize(2.0*data.xyz-1.0)*data.a*HullWidth;
        }
        vec4 hullPosition = ModelViewMat * vec4(Position + offset, 1.0);
        gl_Position = toonHeadPerspective(Position + offset, hullPosition, ProjMat * hullPosition);
        outlineCoverage = 1.0;
    }
    texCoord0 = UV0;
    viewNormal = n;
    viewPos = pos.xyz;
    reflectionHeight = max(Position.y * ReflectionModelScale, 0.0);
}
