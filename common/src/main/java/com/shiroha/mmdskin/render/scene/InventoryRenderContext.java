package com.shiroha.mmdskin.render.scene;

import net.minecraft.world.entity.Entity;
import java.util.Objects;

/** Scoped to the entity dispatcher call made by vanilla's inventory helper. */
public final class InventoryRenderContext {
    private static final ThreadLocal<Entity> RENDERED_ENTITY = new ThreadLocal<>();

    private InventoryRenderContext() {}

    public static boolean isActive() { return RENDERED_ENTITY.get() != null; }
    public static boolean isActive(Entity entity) { return entity != null && RENDERED_ENTITY.get() == entity; }

    public static void render(Entity entity, Runnable rendering) {
        Objects.requireNonNull(entity, "entity");
        Objects.requireNonNull(rendering, "rendering");
        Entity previous = RENDERED_ENTITY.get();
        RENDERED_ENTITY.set(entity);
        try {
            rendering.run();
        } finally {
            if (previous == null) RENDERED_ENTITY.remove();
            else RENDERED_ENTITY.set(previous);
        }
    }
}
