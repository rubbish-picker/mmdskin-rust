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
uniform int SurfaceKind;
uniform sampler2D SurfaceBloom;
uniform vec2 ViewportOrigin, ViewportSize;
layout(location = 0) out vec4 fragColor;
layout(location = 1) out vec4 fragData1;
layout(location = 2) out vec4 fragData2;
layout(location = 3) out vec4 fragData3;
uniform int IsFloorReflection;
uniform float ReflectionFloor;
uniform float ReflectionStrength;
uniform float ReflectionFadeHeight, ReflectionOpacity;
in float reflectionHeight;
void main() {
    vec4 tex = HasBaseTexture != 0 ? texture(Sampler0, texCoord0) : vec4(1.0);
    tex = max(tex * TextureTint + TextureAdd, vec4(0.0));
    float alpha = tex.a * MaterialDiffuse.a * MaterialEdge.a;
    if (SurfaceKind != 0) alpha = 1.0;
    float cutoff = max(AlphaCutoff, .5);
    float alphaWidth = max(fwidth(alpha), 1.0 / 255.0);
    float textureCoverage = smoothstep(cutoff - alphaWidth, cutoff + alphaWidth, alpha);
    if (textureCoverage <= 0.0) discard;
    vec3 ink = mix(OutlineColor, MaterialEdge.rgb, 0.65);
    ink = mix(ink, tex.rgb * MaterialDiffuse.rgb * 0.25, 0.25);
    if (HasMaterialOutlineColor != 0)
        ink = mix(MaterialOutlineColor, MaterialOutlineColor * tex.rgb, OutlineTextureMix);
    if (SurfaceKind != 0) {
        vec3 c = MaterialOutlineColor + characterBloom(SurfaceBloom,(gl_FragCoord.xy-ViewportOrigin)/ViewportSize).rgb;
        c = clamp(c*(1.36*c+.047)/(c*(.93*c+.56)+.14),0.0,1.0);
        ink = mix(c*12.92,1.055*pow(c,vec3(1.0/2.4))-.055,step(.0031308,c));
    }
    fragColor = vec4(ink, textureCoverage * outlineCoverage);
    if (IsFloorReflection != 0) {
        float fade = exp(-reflectionHeight / max(ReflectionFadeHeight, 0.01));
        fade *= exp(-max(length(viewPos) - 3.5, 0.0) * 0.09);
        fragColor = vec4(mix(ink, vec3(0.36, 0.42, 0.50), 0.22),
                fragColor.a * ReflectionOpacity * 0.45 * fade * ReflectionStrength);
    }
    fragData1 = vec4(normalize(viewNormal) * 0.5 + 0.5, 1.0);
    fragData2 = vec4(0.0, 0.0, 0.0, 1.0);
    fragData3 = vec4(0.0, 0.0, 0.0, 1.0);
}
