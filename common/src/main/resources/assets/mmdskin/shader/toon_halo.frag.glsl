#version 330 core
in vec2 uv;
uniform sampler2D SurfaceBloom;
out vec4 color;
void main() {
    vec4 glow = characterBloom(SurfaceBloom,uv);
    float lum = dot(glow.rgb,vec3(.2126,.7152,.0722));
    if (lum < .0001) discard;
    gl_FragDepth = clamp(1.0-glow.a/lum,0.0,1.0);
    vec3 base = vec3(.025,.040,.060);
    vec3 c = base + glow.rgb;
    vec3 mapped = c*(1.36*c+.047)/(c*(.93*c+.56)+.14);
    vec3 initial = base*(1.36*base+.047)/(base*(.93*base+.56)+.14);
    color = vec4(1.055*(pow(mapped,vec3(1.0/2.4))-pow(initial,vec3(1.0/2.4))),0.0);
}
