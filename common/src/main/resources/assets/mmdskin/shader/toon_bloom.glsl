// Approximate the four successive Gaussian widths from the material graph on a filtered pyramid.
vec4 characterBloom(sampler2D source, vec2 uv) {
    float radius = 4.0;
    vec4 sum = vec4(0);
    for (int level=0; level<4; level++) {
        vec2 offset = radius*.42 / vec2(textureSize(source,0));
        float lod = max(0.0, log2(radius*.75));
        sum += textureLod(source,uv+vec2(-offset.x,-offset.y),lod);
        sum += textureLod(source,uv+vec2( offset.x,-offset.y),lod);
        sum += textureLod(source,uv+vec2(-offset.x, offset.y),lod);
        sum += textureLod(source,uv+vec2( offset.x, offset.y),lod);
        radius *= 2.0;
    }
    return sum * (1.5/16.0);
}
