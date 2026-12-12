package com.shiroha.mmdskin.render.material.toon;

import com.google.gson.Gson;
import com.shiroha.mmdskin.bridge.runtime.NativeRenderBackendPort;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import org.lwjgl.opengl.GL33C;

/** Geometry pose is independent of the optional HeadForward used by face lighting. */
public final class ToonHeadPerspective {
    public final ToonMaterialProfile.HeadPerspective settings;
    private final NativeRenderBackendPort engine;
    private final long model;
    private final int bone;
    private final ByteBuffer positions, matrices;
    public float originX, originY, originZ;
    public float centerX, centerY, centerZ;
    public float upX, upY = 1, upZ;
    public int eligibilityTexture;

    public static ToonHeadPerspective create(NativeRenderBackendPort engine, long model,
                                             ToonMaterialProfile.HeadPerspective settings) {
        return settings == null || !settings.enabled() ? null : new ToonHeadPerspective(engine, model, settings);
    }

    private ToonHeadPerspective(NativeRenderBackendPort engine, long model, ToonMaterialProfile.HeadPerspective settings) {
        settings.validate();
        this.engine = engine;
        this.model = model;
        this.settings = settings;
        if (engine.getVertexCount(model) != settings.vertexCount)
            throw new IllegalArgumentException("headPerspective eligibility vertexCount does not match the model");
        String[] names = new Gson().fromJson(engine.getBoneNames(model), String[].class);
        int index = -1;
        for (int i = 0; i < names.length; i++) if (settings.bone.equals(names[i])) { index = i; break; }
        if (index < 0) throw new IllegalArgumentException("Unknown headPerspective bone: " + settings.bone);
        bone = index;
        int count = engine.getBoneCount(model);
        positions = ByteBuffer.allocateDirect(count * 12).order(ByteOrder.nativeOrder());
        matrices = ByteBuffer.allocateDirect(count * 64).order(ByteOrder.nativeOrder());
    }

    public void eligibilityTexture(int texture) {
        int previous = GL33C.glGetInteger(GL33C.GL_TEXTURE_BINDING_2D);
        try {
            GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, texture);
            int width = GL33C.glGetTexLevelParameteri(GL33C.GL_TEXTURE_2D, 0, GL33C.GL_TEXTURE_WIDTH);
            int height = GL33C.glGetTexLevelParameteri(GL33C.GL_TEXTURE_2D, 0, GL33C.GL_TEXTURE_HEIGHT);
            if ((long) width * height < settings.vertexCount)
                throw new IllegalArgumentException("headPerspective eligibility texture is smaller than vertexCount");
            GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_MIN_FILTER, GL33C.GL_NEAREST);
            GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_MAG_FILTER, GL33C.GL_NEAREST);
            GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_BASE_LEVEL, 0);
            GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_MAX_LEVEL, 0);
            eligibilityTexture = texture;
        } finally {
            GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, previous);
        }
    }

    public void update() {
        if (engine.copyBonePositionsToBuffer(model, positions) <= bone
                || engine.copySkinningMatricesToBuffer(model, matrices) <= bone)
            throw new IllegalStateException("Cannot read headPerspective pose");
        int p = bone * 12, m = bone * 64;
        originX = positions.getFloat(p);
        originY = positions.getFloat(p + 4);
        originZ = positions.getFloat(p + 8);
        upX = matrices.getFloat(m + 16);
        upY = matrices.getFloat(m + 20);
        upZ = matrices.getFloat(m + 24);
        float[] offset = settings.centerOffset;
        centerX = originX + matrices.getFloat(m) * offset[0] + upX * offset[1] + matrices.getFloat(m + 32) * offset[2];
        centerY = originY + matrices.getFloat(m + 4) * offset[0] + upY * offset[1] + matrices.getFloat(m + 36) * offset[2];
        centerZ = originZ + matrices.getFloat(m + 8) * offset[0] + upZ * offset[1] + matrices.getFloat(m + 40) * offset[2];
    }

    /** Nearest depth of the configured head envelope; evaluated once per geometry pass. */
    public float minimumDepth(float[] viewRowZ) {
        int m = bone * 64;
        float qx = viewRowZ[0] * matrices.getFloat(m) + viewRowZ[1] * matrices.getFloat(m + 4) + viewRowZ[2] * matrices.getFloat(m + 8);
        float qy = viewRowZ[0] * upX + viewRowZ[1] * upY + viewRowZ[2] * upZ;
        float qz = viewRowZ[0] * matrices.getFloat(m + 32) + viewRowZ[1] * matrices.getFloat(m + 36) + viewRowZ[2] * matrices.getFloat(m + 40);
        float support = Float.NEGATIVE_INFINITY;
        for (float[] point : settings.clipHull)
            support = Math.max(support, qx * point[0] + qy * point[1] + qz * point[2]);
        float centerDepth = -(viewRowZ[0] * centerX + viewRowZ[1] * centerY + viewRowZ[2] * centerZ + viewRowZ[3]);
        return centerDepth - support;
    }
}
