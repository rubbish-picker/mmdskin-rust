// Shared by every Toon geometry pass, including authored and screen-space outlines.
uniform float HeadPerspectiveTanHalfFov;
uniform float HeadPerspectiveWeight;
uniform vec3 HeadPerspectiveOrigin;
uniform vec3 HeadPerspectiveCenter;
uniform vec3 HeadPerspectiveUp;
// Head-local height fade (x,y), radial fade around the head-up axis (z,w).
uniform vec4 HeadPerspectiveRegion;
uniform sampler2D HeadPerspectiveEligibility;
uniform float HeadPerspectiveNearDepth;

vec4 toonHeadPerspective(vec3 modelPosition, vec4 viewPosition, vec4 clip) {
    // Return the original clip value without arithmetic when disabled or orthographic.
    if (HeadPerspectiveTanHalfFov <= 0.0 || HeadPerspectiveWeight <= 0.0 || abs(ProjMat[3][3]) > 0.5)
        return clip;
    float retainedDepth = min(1.0, HeadPerspectiveTanHalfFov * abs(ProjMat[1][1]));
    if (retainedDepth >= 1.0) return clip;
    vec3 up = normalize(HeadPerspectiveUp);
    vec3 relative = modelPosition - HeadPerspectiveOrigin;
    float height = dot(relative, up);
    float radius = length(relative - up * height);
    int stride = textureSize(HeadPerspectiveEligibility, 0).x;
    float eligible = texelFetch(HeadPerspectiveEligibility, ivec2(gl_VertexID % stride, gl_VertexID / stride), 0).r;
    float influence = HeadPerspectiveWeight * eligible
        * smoothstep(HeadPerspectiveRegion.x, HeadPerspectiveRegion.y, height)
        * (1.0 - smoothstep(HeadPerspectiveRegion.z, HeadPerspectiveRegion.w, radius));
    if (influence <= 0.0) return clip;
    float centerDepth = -(ModelViewMat * vec4(HeadPerspectiveCenter, 1.0)).z;
    if (centerDepth <= 0.0) return clip;
    float nearDepth = max(1e-5, ProjMat[3][2] / (ProjMat[2][2] - 1.0));
    // The perspective mapping only has an observable domain at/beyond the real near
    // plane. Freeze its xy scale behind that plane instead of extending it across a
    // virtual-camera pole; original clip.zw still perform the real near-plane clipping.
    float evaluationDepth = max(-viewPosition.z, nearDepth);
    influence *= smoothstep(0.0, 2.0 * nearDepth, centerDepth);
    // Exit continuously before the true near plane cuts into the configured head
    // envelope. The head keeps its real clipping while this projection fades out.
    influence *= smoothstep(0.0, nearDepth, HeadPerspectiveNearDepth - nearDepth);
    float virtualDepth = mix(evaluationDepth, centerDepth, influence * (1.0 - retainedDepth));
    clip.xy *= evaluationDepth / virtualDepth;
    return clip;
}
