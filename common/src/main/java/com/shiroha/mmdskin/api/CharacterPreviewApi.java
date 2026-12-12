package com.shiroha.mmdskin.api;

import com.mojang.blaze3d.vertex.PoseStack;
import com.mojang.blaze3d.systems.RenderSystem;
import com.shiroha.mmdskin.config.UIConstants;
import com.shiroha.mmdskin.model.runtime.ManagedModel;
import com.shiroha.mmdskin.model.runtime.ModelRequestKey;
import com.shiroha.mmdskin.player.sync.PlayerModelSyncService;
import com.shiroha.mmdskin.render.bootstrap.ClientRenderRuntime;
import com.shiroha.mmdskin.render.scene.RenderScene;
import net.minecraft.client.Minecraft;
import net.minecraft.client.player.AbstractClientPlayer;
import net.minecraft.client.renderer.GameRenderer;
import org.joml.Vector3f;
import org.joml.Matrix4f;
import org.joml.Matrix3f;
import com.mojang.blaze3d.vertex.VertexSorting;

/** Explicit GUI rendering contract. Preview animation/physics never shares the world instance. */
public final class CharacterPreviewApi {
    private static Session active;
    private static ModelRequestKey loadedKey;
    private static long nextFrame;
    private static final com.shiroha.mmdskin.render.material.toon.PreviewMultisampleTarget ANTIALIAS =
            new com.shiroha.mmdskin.render.material.toon.PreviewMultisampleTarget();

    private CharacterPreviewApi() {}

    public static String selectedModel() {
        return com.shiroha.mmdskin.ui.selector.ModelSelectorServices.modelSelection().getCurrentModel();
    }

    public static String[] availableModels() {
        return com.shiroha.mmdskin.ui.selector.ModelSelectorServices.modelSelection().loadModelCards().stream()
                .map(com.shiroha.mmdskin.ui.selector.application.ModelSelectionApplicationService.ModelCard::displayName)
                .toArray(String[]::new);
    }

    public static void selectModel(String name) {
        if (java.util.Arrays.stream(availableModels()).noneMatch(name::equals))
            throw new IllegalArgumentException("Unknown player model: " + name);
        release();
        com.shiroha.mmdskin.ui.selector.ModelSelectorServices.modelSelection().selectModel(name);
    }

    public static void beginFrame() {
        if (active != null) throw new IllegalStateException("Character preview frame is already active");
        active = new Session(++nextFrame);
    }

    public static void endFrame() {
        Session session = active;
        active = null;
        if (session != null) session.state.restore();
    }

    public static void setMirror(boolean mirror) {
        if (active != null) active.mirror = mirror;
    }

    public static void setFloorReflection(boolean mirror, float groundY, float strength) {
        if (active == null) return;
        active.mirror = mirror;
        active.groundY = groundY;
        active.reflectionStrength = strength;
    }

    /** The panel background and model consume this exact same camera snapshot. */
    public static void setCamera(Matrix4f view, Matrix4f projection, float floorVisibility,
                                 float fadeHeight, float opacity) {
        if (active == null) return;
        active.view = new Matrix4f(view);
        active.projection = new Matrix4f(projection);
        active.floorVisibility = Math.max(0, Math.min(1, floorVisibility));
        active.fadeHeight = Math.max(.01f, fadeHeight);
        active.opacity = Math.max(0, Math.min(1, opacity));
    }

    public static boolean isReflecting() {
        return active != null && active.mirror;
    }

    public static float reflectionFloor() {
        return active == null ? 0 : active.floor;
    }

    public static float reflectionStrength() {
        return active == null || !active.mirror ? 0 : active.reflectionStrength * active.floorVisibility;
    }

    public static float reflectionFadeHeight() { return active == null ? .45f : active.fadeHeight; }
    public static float reflectionOpacity() { return active == null ? .18f : active.opacity; }
    public static float reflectionModelScale() { return active == null ? .09f : active.modelScale; }

    public static boolean isActive() { return active != null; }
    public static boolean hasFixedPose() { return active != null && active.fixedPose; }

    public static void release() {
        endFrame();
        if (loadedKey != null) ClientRenderRuntime.get().modelRepository().reloadSubject(loadedKey);
        loadedKey = null;
    }

    public static boolean render(AbstractClientPlayer player, float partialTick, PoseStack pose, int light) {
        Session session = active;
        if (session == null) return false;
        String name = PlayerModelSyncService.getPlayerModel(player.getUUID(), player.getName().getString(),
                Minecraft.getInstance().player == player);
        if (name == null || name.isBlank() || UIConstants.DEFAULT_MODEL_NAME.equals(name)) return false;
        return renderModel(name, player, partialTick, pose, light);
    }

    /** Render a selected appearance for a character panel, including before joining a world. */
    public static boolean renderModel(String name, AbstractClientPlayer player, float partialTick, PoseStack pose, int light) {
        Session session = active;
        if (session == null) return false;
        ModelRequestKey key = ModelRequestKey.scene("character-preview:" + (player == null ? "menu" : player.getStringUUID()), name);
        if (!key.equals(loadedKey)) {
            if (loadedKey != null) ClientRenderRuntime.get().modelRepository().reloadSubject(loadedKey);
            loadedKey = key;
        }
        ManagedModel model = ClientRenderRuntime.get().modelRepository().acquire(key);
        if (model == null) return true;
        if (model.entityState().layerAnimationKeys[0] == null) {
            String animation = java.nio.file.Files.isRegularFile(java.nio.file.Path.of(model.modelInstance().getModelDir(),
                    "anims", "character-panel.vmd")) ? "character-panel" : "idle";
            model.modelInstance().changeAnim(model.animationLibrary().animation(animation), 0);
            model.modelInstance().setLayerLoop(0, true);
            model.entityState().layerAnimationKeys[0] = animation;
        }
        // The native renderer uploads its matrix directly. Unlike vanilla's buffered
        // entity rendering, it does not prepend RenderSystem's GUI model-view matrix.
        // Keep the host's layout and camera transforms, including Forge's GUI depth.
        PoseStack previewPose = new PoseStack();
        if (session.view != null) {
            previewPose.last().pose().set(session.view);
            previewPose.last().normal().set(new Matrix3f(session.view).invert().transpose());
            if (session.mirror) previewPose.scale(1, -1, 1);
        } else {
            previewPose.last().pose().set(RenderSystem.getModelViewMatrix()).mul(pose.last().pose());
            previewPose.last().normal().set(RenderSystem.getModelViewStack().last().normal())
                    .mul(pose.last().normal());
        }
        float scale = model.renderProperties().modelScale();
        previewPose.scale(scale, scale, scale);
        session.modelScale = .09f * scale * com.shiroha.mmdskin.config.ModelConfigManager.getConfig(name).modelScale;
        Matrix4f previousProjection = new Matrix4f(RenderSystem.getProjectionMatrix());
        var previousSorting = RenderSystem.getVertexSorting();
        var state = new PreviewGlState();
        try (var target = ANTIALIAS.begin()) {
            if (session.projection != null)
                RenderSystem.setProjectionMatrix(session.projection, VertexSorting.DISTANCE_TO_ORIGIN);
            RenderSystem.setShader(GameRenderer::getRendertypeEntityTranslucentShader);
            if (session.mirror) {
                if (session.view == null) try (var stack = org.lwjgl.system.MemoryStack.stackPush()) {
                    var viewport = stack.mallocInt(4);
                    org.lwjgl.opengl.GL33C.glGetIntegerv(org.lwjgl.opengl.GL33C.GL_VIEWPORT, viewport);
                    var projected = RenderSystem.getModelViewMatrix().transformPosition(new Vector3f(0, session.groundY, 0));
                    RenderSystem.getProjectionMatrix().transformProject(projected);
                    session.floor = viewport.get(1) + (projected.y * .5f + .5f) * viewport.get(3);
                }
                var winding = org.lwjgl.opengl.GL33C.glGetInteger(org.lwjgl.opengl.GL33C.GL_FRONT_FACE);
                org.lwjgl.opengl.GL33C.glFrontFace(winding == org.lwjgl.opengl.GL33C.GL_CCW
                        ? org.lwjgl.opengl.GL33C.GL_CW : org.lwjgl.opengl.GL33C.GL_CCW);
            }
            session.fixedPose = "character-panel".equals(model.entityState().layerAnimationKeys[0]);
            model.modelInstance().render(player, session.view == null ? 180 : 0, 0, new Vector3f(), partialTick, previewPose, light,
                    new RenderScene.Builder().sceneType(RenderScene.SceneType.GUI)
                            .fixedPose(session.fixedPose)
                            .mirror(session.mirror).frameId(session.frame).build());
        } finally {
            RenderSystem.setProjectionMatrix(previousProjection, previousSorting);
            state.restore();
        }
        return true;
    }

    private static final class Session {
        final long frame;
        final PreviewGlState state = new PreviewGlState();
        boolean mirror;
        float groundY;
        float floor;
        float reflectionStrength = 1;
        Matrix4f view, projection;
        float floorVisibility = 1;
        float fadeHeight = .45f;
        float opacity = .18f;
        float modelScale = .09f;
        boolean fixedPose;
        Session(long frame) { this.frame = frame; }
    }
}
