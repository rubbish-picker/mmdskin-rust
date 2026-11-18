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

    public static boolean isActive() { return active != null; }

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
        ModelRequestKey key = ModelRequestKey.scene("character-preview:" + player.getStringUUID(), name);
        if (!key.equals(loadedKey)) {
            if (loadedKey != null) ClientRenderRuntime.get().modelRepository().reloadSubject(loadedKey);
            loadedKey = key;
        }
        ManagedModel model = ClientRenderRuntime.get().modelRepository().acquire(key);
        if (model == null) return true;
        if (model.entityState().layerAnimationKeys[0] == null) {
            model.modelInstance().changeAnim(model.animationLibrary().animation("idle"), 0);
            model.modelInstance().setLayerLoop(0, true);
            model.entityState().layerAnimationKeys[0] = "idle";
        }
        // The native renderer uploads its matrix directly. Unlike vanilla's buffered
        // entity rendering, it does not prepend RenderSystem's GUI model-view matrix.
        // Keep the host's layout and camera transforms, including Forge's GUI depth.
        PoseStack previewPose = new PoseStack();
        previewPose.last().pose().set(RenderSystem.getModelViewMatrix()).mul(pose.last().pose());
        previewPose.last().normal().set(RenderSystem.getModelViewStack().last().normal())
                .mul(pose.last().normal());
        float scale = model.renderProperties().modelScale();
        previewPose.scale(scale, scale, scale);
        RenderSystem.setShader(GameRenderer::getRendertypeEntityTranslucentShader);
        try (var target = ANTIALIAS.begin()) {
            model.modelInstance().render(player, 180, 0, new Vector3f(), partialTick, previewPose, light,
                    new RenderScene.Builder().sceneType(RenderScene.SceneType.GUI)
                            .mirror(session.mirror).frameId(session.frame).build());
        }
        return true;
    }

    private static final class Session {
        final long frame;
        final PreviewGlState state = new PreviewGlState();
        boolean mirror;
        Session(long frame) { this.frame = frame; }
    }
}
