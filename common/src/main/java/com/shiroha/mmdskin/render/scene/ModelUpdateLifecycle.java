package com.shiroha.mmdskin.render.scene;

import net.minecraft.client.Minecraft;
import net.minecraft.world.entity.Entity;

/** Per-model update claim. It must guard state synchronization as well as native ticking. */
public final class ModelUpdateLifecycle {
    private long lastSharedFrame = -1;
    private long observedLocalDiscontinuity = -1;

    public Claim claim(Entity entity, RenderScene scene) {
        if (scene == null || (!scene.isWorldScene() && !scene.isInventoryScene())) {
            return new Claim(true, false);
        }
        long frame = RenderFrameClock.currentFrameId();
        long previousSharedFrame = lastSharedFrame;
        if (frame >= 0 && frame == lastSharedFrame) return new Claim(false, false);
        if (frame >= 0) lastSharedFrame = frame;

        boolean reset = false;
        if (entity != null && entity == Minecraft.getInstance().player) {
            long version = RenderFrameClock.localDiscontinuityVersion();
            // A first-person inventory can resume drawing while the world body
            // remains hidden. Only that explicit hidden-state gap resets here;
            // ordinary LOD gaps and continuously drawn inventories do not.
            boolean resumedHiddenBody = RenderFrameClock.localWorldBodyHidden()
                    && previousSharedFrame >= 0 && frame > previousSharedFrame + 1;
            reset = observedLocalDiscontinuity != version || resumedHiddenBody;
            observedLocalDiscontinuity = version;
        }
        return new Claim(true, reset);
    }

    public record Claim(boolean updateAllowed, boolean resetRequired) {}
}
