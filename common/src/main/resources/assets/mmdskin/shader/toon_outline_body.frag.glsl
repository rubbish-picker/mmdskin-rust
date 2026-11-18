#version 330 core
in vec2 texCoord0;
in vec3 viewNormal;
in vec3 viewPos;
in float outlineCoverage;
uniform sampler2D Sampler0;
uniform int HasBaseTexture;
uniform vec4 MaterialDiffuse, MaterialEdge, TextureTint, TextureAdd;
uniform vec3 OutlineColor;
uniform int HasMaterialOutlineColor;
uniform vec3 MaterialOutlineColor;
uniform float OutlineTextureMix;
uniform float AlphaCutoff;
layout(location = 0) out vec4 fragColor;
layout(location = 1) out vec4 fragData1;
layout(location = 2) out vec4 fragData2;
layout(location = 3) out vec4 fragData3;
void main() {
    vec4 tex = HasBaseTexture != 0 ? texture(Sampler0, texCoord0) : vec4(1.0);
    tex = max(tex * TextureTint + TextureAdd, vec4(0.0));
    float alpha = tex.a * MaterialDiffuse.a * MaterialEdge.a;
    float cutoff = max(AlphaCutoff, .5);
    float alphaWidth = max(fwidth(alpha), 1.0 / 255.0);
    float textureCoverage = smoothstep(cutoff - alphaWidth, cutoff + alphaWidth, alpha);
    if (textureCoverage <= 0.0) discard;
    vec3 ink = mix(OutlineColor, MaterialEdge.rgb, 0.65);
    ink = mix(ink, tex.rgb * MaterialDiffuse.rgb * 0.25, 0.25);
    if (HasMaterialOutlineColor != 0)
        ink = mix(MaterialOutlineColor, MaterialOutlineColor * tex.rgb, OutlineTextureMix);
    fragColor = vec4(ink, textureCoverage * outlineCoverage);
    fragData1 = vec4(normalize(viewNormal) * 0.5 + 0.5, 1.0);
    fragData2 = vec4(0.0, 0.0, 0.0, 1.0);
    fragData3 = vec4(0.0, 0.0, 0.0, 1.0);
}
