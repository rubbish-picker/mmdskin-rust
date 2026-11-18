package com.shiroha.mmdskin.render.material.toon;

import com.google.gson.Gson;
import com.shiroha.mmdskin.bridge.runtime.NativeRenderBackendPort;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;

/** One model-owned, thread-safe skeleton snapshot shared by all face materials. */
public final class ToonHeadPose {
    private final NativeRenderBackendPort engine;
    private final long model;
    private final int bone;
    private final ByteBuffer matrices;
    public float x, y, z = 1;

    public ToonHeadPose(NativeRenderBackendPort engine, long model, String name) {
        this.engine = engine;
        this.model = model;
        String[] names = new Gson().fromJson(engine.getBoneNames(model), String[].class);
        int index = -1;
        for (int i = 0; i < names.length; i++) if (name.equals(names[i])) { index = i; break; }
        if (index < 0) throw new IllegalArgumentException("Unknown rendering headBone: " + name);
        bone = index;
        matrices = ByteBuffer.allocateDirect(engine.getBoneCount(model) * 64).order(ByteOrder.nativeOrder());
    }

    public void update() {
        if (engine.copySkinningMatricesToBuffer(model, matrices) <= bone)
            throw new IllegalStateException("Cannot read toon head pose");
        // PMX faces +Z after the engine's handedness conversion. Transform a direction (w=0).
        int offset = bone * 64 + 32;
        x = matrices.getFloat(offset);
        y = matrices.getFloat(offset + 4);
        z = matrices.getFloat(offset + 8);
    }
}
