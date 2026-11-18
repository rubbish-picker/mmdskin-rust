#version 330 core
in vec2 texCoord0;
in vec3 viewNormal;
in vec3 viewPos;
in vec3 viewLightDir;
uniform sampler2D Sampler0, SphereTexture, ToonTexture, NormalTexture;
uniform int HasBaseTexture, HasToonTexture, HasNormalTexture, SphereMode;
uniform int NormalEncoding;
uniform vec4 MaterialDiffuse, TextureTint, TextureAdd;
uniform vec4 SphereTint, SphereAdd, ToonTint, ToonAdd;
uniform sampler2D FaceMask;
uniform int HasFaceMask, MaskPass;
uniform vec2 ViewportSize, ViewportOrigin;
uniform float BangsOpacity, EyeShadeStrength;
uniform float BangsReveal, CelThreshold, CelSoftness, FaceNormalFlatten, MaterialRimStrength;
uniform int HasMaterialShadowColor;
uniform vec3 MaterialShadowColor;
uniform vec3 BaseColorTint;
uniform float BaseColorContrast;
uniform float FaceTextureSoftening;
uniform vec3 FaceSkinColor, FaceShadowColor;
uniform int HasFaceShadowColor;
uniform int MaterialCelLevels;
uniform vec3 HeadForward;
uniform mat4 ModelViewMat, ProjMat;
uniform sampler2D RimDepth;
uniform int HasRimDepth;
uniform float RimWidthPixels, RimDepthThreshold;
uniform vec3 MaterialSpecular;
uniform float MaterialShininess, MaterialShadow, MaterialSpecularStrength;
uniform float HairSpecularShift, HairSpecularPower;
uniform int MaterialKind, TransparencyPass;
uniform float SphereStrength, ToonStrength, NormalStrength, NormalGreenSign;
uniform float LightIntensity, RimPower, RimIntensity, SpecularPower, SpecularIntensity, AlphaCutoff;
uniform int ToonLevels;
uniform vec3 ShadowColor;
layout(location = 0) out vec4 fragColor;
layout(location = 1) out vec4 fragData1;
layout(location = 2) out vec4 fragData2;
layout(location = 3) out vec4 fragData3;

// Textures use RGBA uploads; lighting is evaluated in linear space.
vec3 linearColor(vec3 c) {
    c = max(c, vec3(0.0));
    return mix(c / 12.92, pow((c + 0.055) / 1.055, vec3(2.4)), step(vec3(0.04045), c));
}
vec3 displayColor(vec3 c) {
    c = max(c, vec3(0.0));
    return mix(c * 12.92, 1.055 * pow(c, vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), c));
}
// Hard bands with only a pixel-wide transition to reduce edge aliasing.
float celStep(float threshold, float value) {
    float width = max(fwidth(value), 0.0001);
    return smoothstep(threshold - width, threshold + width, value);
}
// Adapted from GetRim in kaze-mio/UnityGenshinToonShader (MIT, see bundled license).
// This pass uses this model's opaque depth, independent of Minecraft/Iris attachments.
float depthRim(vec3 normal, vec3 viewDir) {
    if (HasRimDepth == 0 || MaterialRimStrength <= 0.0) return 0.0;
    vec2 uv = (gl_FragCoord.xy - ViewportOrigin) / ViewportSize;
    vec2 offset = normal.xy * RimWidthPixels / ViewportSize;
    float neighbor = texture(RimDepth, uv + offset).g;
    float current = texture(RimDepth, uv).g;
    // Hidden/translucent surfaces do not create a second rim behind the front surface.
    float visible = 1.0 - step(max(RimDepthThreshold, 0.001), abs(current + viewPos.z));
    float edge = smoothstep(0.0, RimDepthThreshold, neighbor - current);
    float fresnel = pow(clamp(1.0 - dot(normal, viewDir), 0.0, 1.0), max(RimPower, 1.0));
    return edge * fresnel * visible;
}
vec3 surfaceNormal() {
    vec3 n = normalize(viewNormal) * (gl_FrontFacing ? 1.0 : -1.0);
    if (HasNormalTexture == 0) return n;
    vec3 dp1 = dFdx(viewPos), dp2 = dFdy(viewPos);
    vec2 duv1 = dFdx(texCoord0), duv2 = dFdy(texCoord0);
    vec3 p2 = cross(dp2, n), p1 = cross(n, dp1);
    vec3 t = p2 * duv1.x + p1 * duv2.x;
    vec3 b = p2 * duv1.y + p1 * duv2.y;
    float length2 = max(dot(t, t), dot(b, b));
    if (length2 < 1e-12) return n;
    vec3 map = texture(NormalTexture, texCoord0).xyz * 2.0 - 1.0;
    if (NormalEncoding == 1) map.z = sqrt(max(1.0 - dot(map.xy, map.xy), 0.0));
    map.xy *= vec2(NormalStrength, NormalStrength * NormalGreenSign);
    map.z = max(map.z, 0.05);
    return normalize(mat3(t * inversesqrt(length2), b * inversesqrt(length2), n) * normalize(map));
}
void main() {
    vec4 tex = HasBaseTexture != 0 ? texture(Sampler0, texCoord0) : vec4(1.0);
    tex = max(tex * TextureTint + TextureAdd, vec4(0.0));
    float alpha = clamp(tex.a * MaterialDiffuse.a, 0.0, 1.0);
    if (MaskPass != 0) {
        if (alpha < 0.995) discard;
        float surface = MaterialKind == 1 || MaterialKind == 5 ? 1.0 + BangsReveal : 0.0;
        fragColor = MaskPass == 2 ? vec4(0.0, -viewPos.z, 0.0, 1.0)
            : vec4(surface, gl_FragCoord.z, 0.0, 1.0);
        fragData1 = fragData2 = fragData3 = vec4(0.0);
        return;
    }
    if (TransparencyPass == 2) {
        if (alpha < AlphaCutoff) discard;
        fragColor = fragData1 = fragData2 = fragData3 = vec4(0.0);
        return; // Color writes are disabled; only restore the bangs' depth coverage.
    }
    if (HasFaceMask != 0 && BangsOpacity < 1.0) {
        vec2 uv = (gl_FragCoord.xy - ViewportOrigin) / ViewportSize;
        vec2 mask = texture(FaceMask, uv).rg;
        // Reveal eye/brow details, not the entire forehead or the scene behind the head.
        if (mask.r > 0.5 && mask.g > gl_FragCoord.z + 1e-6) {
            vec2 pixel = 1.0 / ViewportSize;
            float reveal = 0.0;
            for (int y = -1; y <= 1; y++) for (int x = -1; x <= 1; x++)
                reveal += clamp(texture(FaceMask, uv + vec2(x, y) * pixel).r - 1.0, 0.0, 1.0) / 9.0;
            alpha *= mix(1.0, BangsOpacity, reveal);
        }
    }
    if (alpha < AlphaCutoff) discard;
    // Opaque texels establish depth before translucent texels blend.
    if (TransparencyPass == 0 && alpha < 0.995) discard;
    if (TransparencyPass == 1 && alpha >= 0.995) discard;

    vec3 baseColor = max((tex.rgb - .5) * BaseColorContrast + .5, vec3(0));
    if (MaterialKind == 1 && FaceTextureSoftening > 0.0) {
        // Some MMD face textures bake soft nose highlights and cheek shading into albedo.
        // Compress only the bright skin range; leave dark lip/eyelash lines intact.
        float luminance = dot(baseColor, vec3(0.2126, 0.7152, 0.0722));
        float skinRange = smoothstep(0.55, 0.8, luminance);
        baseColor = mix(baseColor, FaceSkinColor, skinRange * FaceTextureSoftening);
    }
    vec3 albedo = linearColor(baseColor * BaseColorTint) * max(MaterialDiffuse.rgb, vec3(0.0));
    albedo *= 1.0 - EyeShadeStrength * smoothstep(0.45, 0.82, texCoord0.y);
    vec3 normal = surfaceNormal();
    vec3 geometryNormal = normalize(viewNormal) * (gl_FrontFacing ? 1.0 : -1.0);
    if (MaterialKind == 1 && FaceNormalFlatten > 0.0) {
        vec3 faceForward = normalize(mat3(ModelViewMat) * HeadForward);
        normal = normalize(mix(geometryNormal, faceForward, FaceNormalFlatten));
    }
    vec3 lightDir = normalize(viewLightDir);
    // GUI translations are not a perspective camera position.
    vec3 viewDir = abs(ProjMat[3][3]) > 0.5 ? vec3(0.0, 0.0, 1.0) : normalize(-viewPos);
    float ndl = dot(normal, lightDir);
    float halfLambert = ndl * 0.5 + 0.5;
    int levels = MaterialCelLevels > 0 ? MaterialCelLevels : ToonLevels;
    float steps = float(max(levels - 1, 1));
    float scaled = halfLambert * steps;
    float bandWidth = max(CelSoftness, max(fwidth(ndl), 0.0001));
    float ramp = levels == 2 ? smoothstep(CelThreshold - bandWidth, CelThreshold + bandWidth, ndl)
        : clamp((floor(scaled) + celStep(0.5, fract(scaled))) / steps, 0.0, 1.0);
    if (MaterialKind == 5) ramp = 1.0;
    vec3 shadowColor = HasMaterialShadowColor != 0 ? MaterialShadowColor : ShadowColor;
    if (MaterialKind == 1 && HasFaceShadowColor != 0) shadowColor = FaceShadowColor;
    vec3 shade = linearColor(clamp(shadowColor, 0.0, 1.0));
    if (HasToonTexture != 0) {
        // Native texture loading flips rows, so the authored top (light) is v=1.
        float margin = 0.5 / float(textureSize(ToonTexture, 0).y);
        vec4 rampTex = textureLod(ToonTexture, vec2(0.5, clamp(ramp, margin, 1.0 - margin)), 0.0) * ToonTint + ToonAdd;
        vec3 authoredRamp = linearColor(rampTex.rgb);
        // The PMX ramp and art-directed tint describe the same shadow. Blend them
        // before applying its strength, rather than multiplying two full shadows.
        shade = mix(shade, authoredRamp, ToonStrength);
    }
    vec3 illumination = mix(vec3(1.0), shade, MaterialShadow * (1.0 - ramp));
    float environment = clamp(LightIntensity, 0.05, 1.0);
    vec3 color = albedo * illumination * environment;
    vec3 halfDir = normalize(lightDir + viewDir);
    float gloss = max(MaterialShininess, SpecularPower * 0.5);
    float highlight = pow(max(dot(normal, halfDir), 0.0), max(gloss, 8.0));
    if (MaterialKind == 3) {
        // Longitudinal UVs define the strand direction. Kajiya-Kay reflection
        // produces a band across strands rather than a round plastic highlight.
        vec3 dp1 = dFdx(viewPos), dp2 = dFdy(viewPos);
        vec2 duv1 = dFdx(texCoord0), duv2 = dFdy(texCoord0);
        float det = duv1.x * duv2.y - duv1.y * duv2.x;
        highlight = 0.0;
        if (abs(det) > 1e-10) {
            vec3 strand = normalize((dp2 * duv1.x - dp1 * duv2.x) / det);
            strand = normalize(strand + geometryNormal * HairSpecularShift);
            float tangentHalf = dot(strand, halfDir);
            float strandSpecular = pow(sqrt(max(1.0 - tangentHalf * tangentHalf, 0.0)), HairSpecularPower);
            float aaWidth = max(fwidth(strandSpecular), .03);
            highlight = smoothstep(.45 - aaWidth, .45 + aaWidth, strandSpecular);
        }
    } else {
        highlight = celStep(0.5, highlight);
    }
    highlight *= celStep(CelThreshold, ndl);
    // Face and eyes keep their authored texture detail; no nose/eye-socket specular blobs.
    if (MaterialKind == 1 || MaterialKind == 5) highlight = 0.0;
    vec3 specularTint = mix(vec3(1.0), albedo, MaterialKind == 4 ? 0.55 : 0.15);
    color += specularTint * (MaterialSpecular + vec3(MaterialSpecularStrength))
        * highlight * (0.15 + SpecularIntensity) * environment;
    // PMX modes 1/2 use view-space normals. Mode 3 requires additional UVs.
    if (MaterialKind != 1 && (SphereMode == 1 || SphereMode == 2)) {
        vec2 uv = normal.xy * 0.5 + 0.5;
        vec2 margin = 0.5 / vec2(textureSize(SphereTexture, 0));
        uv = clamp(uv, margin, 1.0 - margin);
        vec3 sphere = linearColor((texture(SphereTexture, uv) * SphereTint + SphereAdd).rgb);
        if (SphereMode == 1) color *= mix(vec3(1.0), sphere, clamp(SphereStrength, 0.0, 1.0));
        else color += sphere * SphereStrength * environment;
    }
    float rim = depthRim(geometryNormal, viewDir) * celStep(-0.15, dot(geometryNormal, lightDir));
    color += mix(albedo, vec3(1.0), 0.25) * rim * RimIntensity * MaterialRimStrength * environment;
    fragColor = vec4(displayColor(color), TransparencyPass == 0 ? 1.0 : alpha);
    fragData1 = vec4(normal * 0.5 + 0.5, 1.0);
    fragData2 = vec4(0.0, 0.0, 0.0, 1.0);
    fragData3 = vec4(0.0, 0.0, 0.0, 1.0);
}
