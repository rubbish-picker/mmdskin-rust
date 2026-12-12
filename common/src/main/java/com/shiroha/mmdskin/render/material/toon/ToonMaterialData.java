package com.shiroha.mmdskin.render.material.toon;

import java.nio.ByteBuffer;

/** PMX parameters plus resolved GPU textures. Native material morphs use two 28-float blocks. */
public final class ToonMaterialData {
    public float[] diffuse = {1, 1, 1, 1};
    public float[] specular = {0, 0, 0};
    public float shininess;
    public float[] edgeColor = {0, 0, 0, 1};
    public float edgeScale = 1;
    public boolean edgeEnabled;
    public int sphereMode;
    public transient int sphereTexture;
    public transient int toonTexture;
    public transient int normalTexture;
    public transient ToonHeadPose headPose;
    public transient ToonHeadPerspective headPerspective;
    public transient ToonMaterialProfile.Style style = new ToonMaterialProfile.Style();

    public static float morph(float base, ByteBuffer buffer, int material, int component) {
        int offset = material * 56 * Float.BYTES;
        if (buffer == null || material < 0 || offset + 56 * Float.BYTES > buffer.capacity()) return base;
        return base * buffer.getFloat(offset + component * Float.BYTES)
            + buffer.getFloat(offset + (28 + component) * Float.BYTES);
    }
}
