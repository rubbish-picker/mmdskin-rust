package com.shiroha.mmdskin.render.material.toon;

import com.mojang.blaze3d.systems.RenderSystem;
import com.shiroha.mmdskin.api.CharacterPreviewApi;
import com.shiroha.mmdskin.render.shader.ToonShaderBase;
import com.shiroha.mmdskin.render.material.ModelMaterial;
import com.shiroha.mmdskin.render.material.SubMeshDrawHelper.AlphaResolver;
import org.lwjgl.opengl.GL33C;
import org.lwjgl.system.MemoryStack;
import java.nio.ByteBuffer;
import java.util.Arrays;

/** Shared CPU/GPU path, with a separate nearest-surface mask for face-only bangs transparency. */
public final class ToonMaterialRenderer {
    private static final ToonFaceMask FACE_MASK = new ToonFaceMask();
    private static final ToonFaceMask RIM_DEPTH = new ToonFaceMask();
    private static final ToonFaceMask BLOOM = new ToonFaceMask(true);
    private static final ToonHalo HALO = new ToonHalo();
    private ToonMaterialRenderer() {}

    public static void releaseTargets() {
        FACE_MASK.dispose();
        RIM_DEPTH.dispose();
        BLOOM.dispose();
        HALO.dispose();
    }

    public static void draw(ToonShaderBase shader, ModelMaterial[] materials, ByteBuffer meshes,
                            ByteBuffer morphs, int count, int indexSize, int indexType,
                            AlphaResolver alphaResolver, boolean outline) {
        draw(shader, materials, meshes, morphs, count, indexSize, indexType, alphaResolver, outline,
                com.shiroha.mmdskin.api.CharacterPreviewApi.hasFixedPose());
    }

    public static void draw(ToonShaderBase shader, ModelMaterial[] materials, ByteBuffer meshes,
                            ByteBuffer morphs, int count, int indexSize, int indexType,
                            AlphaResolver alphaResolver, boolean outline, boolean panelPose) {
        ToonMaterialUniforms uniforms = outline ? shader.outlineMaterials : shader.mainMaterials;
        uniforms.panelPose(outline && panelPose);
        boolean reflecting = CharacterPreviewApi.isReflecting();
        uniforms.reflection(reflecting, CharacterPreviewApi.reflectionFloor(), CharacterPreviewApi.reflectionStrength());
        int activeTexture = GL33C.glGetInteger(GL33C.GL_ACTIVE_TEXTURE);
        boolean depthMask = GL33C.glGetBoolean(GL33C.GL_DEPTH_WRITEMASK);
        boolean cull = GL33C.glIsEnabled(GL33C.GL_CULL_FACE);
        boolean polygonOffset = GL33C.glIsEnabled(GL33C.GL_POLYGON_OFFSET_FILL);
        float offsetFactor = GL33C.glGetFloat(GL33C.GL_POLYGON_OFFSET_FACTOR);
        float offsetUnits = GL33C.glGetFloat(GL33C.GL_POLYGON_OFFSET_UNITS);
        boolean authored = Arrays.stream(materials).anyMatch(m -> m.toon.style.surfaces != null);
        boolean headPerspective = materials.length > 0 && materials[0].toon.headPerspective != null;
        int[] boundTextures = new int[headPerspective ? 13 : authored ? 12 : 6];
        for (int unit = 0; unit < boundTextures.length; unit++) {
            GL33C.glActiveTexture(GL33C.GL_TEXTURE0 + unit);
            boundTextures[unit] = GL33C.glGetInteger(GL33C.GL_TEXTURE_BINDING_2D);
        }
        try (MemoryStack stack = MemoryStack.stackPush()) {
            var viewport = stack.mallocInt(4);
            GL33C.glGetIntegerv(GL33C.GL_VIEWPORT, viewport);
            uniforms.viewport(viewport.get(2), viewport.get(3));
            // Bloom is the first model-geometry pass. All following passes share this snapshot.
            if (!outline && materials.length > 0 && materials[0].toon.headPerspective != null)
                materials[0].toon.headPerspective.update();
            uniforms.headPerspectiveDepth(materials.length == 0 ? null : materials[0].toon.headPerspective);
            if (authored) {
                uniforms.bloomTexture();
                if (!outline) {
                    BLOOM.enabled = true;
                    GL33C.glActiveTexture(GL33C.GL_TEXTURE10);
                    GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, 0);
                    uniforms.bloomPass();
                    int w = Math.max(1, viewport.get(2) / 4), h = Math.max(1, viewport.get(3) / 4);
                    BLOOM.render(w, h, 0, () -> drawMeshes(uniforms, materials, meshes, morphs, count,
                            indexSize, indexType, alphaResolver, false, false, false));
                    BLOOM.bind(10);
                    BLOOM.buildMipmaps();
                    if (!reflecting) HALO.draw();
                } else BLOOM.bind(10);
            }
            if (!outline) {
                if (materials.length > 0 && materials[0].toon.headPose != null) materials[0].toon.headPose.update();
                RIM_DEPTH.enabled = authored || (shader.isRimLightEnabled() && Arrays.stream(materials).anyMatch(m -> m.toon.style.rim() > 0));
                uniforms.rimDepth(false);
                if (RIM_DEPTH.enabled) {
                    GL33C.glActiveTexture(GL33C.GL_TEXTURE5);
                    GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, 0);
                    uniforms.rimDepthPass();
                    RIM_DEPTH.render(viewport.get(2), viewport.get(3), 100000, () ->
                        drawMeshes(uniforms, materials, meshes, morphs, count, indexSize, indexType, alphaResolver, false, false, false));
                }
                FACE_MASK.enabled = Arrays.stream(materials).anyMatch(m -> m.toon.style.bangsOpacity() < 1);
                uniforms.faceMask(false, 0, 0);
                if (FACE_MASK.enabled) {
                    uniforms.maskPass(true);
                    uniforms.transparencyPass(0);
                    FACE_MASK.render(viewport.get(2), viewport.get(3), () ->
                        drawMeshes(uniforms, materials, meshes, morphs, count, indexSize, indexType, alphaResolver, false, true, false));
                }
            }
            uniforms.maskPass(false);
            RIM_DEPTH.bind(5);
            uniforms.rimDepth(RIM_DEPTH.enabled);
            FACE_MASK.bind();
            uniforms.faceMask(FACE_MASK.enabled, viewport.get(0), viewport.get(1));
            for (int pass = 0; pass < (outline ? 1 : 2); pass++) {
                uniforms.transparencyPass(pass);
                RenderSystem.depthMask(!outline && pass == 0 && depthMask);
                drawMeshes(uniforms, materials, meshes, morphs, count, indexSize, indexType, alphaResolver, outline, false, false);
            }
            if (!outline && FACE_MASK.enabled) {
                // Preserve the blended eye color, then occlude outlines drawn behind the bangs.
                var colorMask = stack.malloc(4);
                GL33C.glGetBooleanv(GL33C.GL_COLOR_WRITEMASK, colorMask);
                try {
                    GL33C.glColorMask(false, false, false, false);
                    RenderSystem.depthMask(depthMask);
                    uniforms.transparencyPass(2);
                    drawMeshes(uniforms, materials, meshes, morphs, count, indexSize, indexType, alphaResolver, false, false, true);
                } finally {
                    GL33C.glColorMask(colorMask.get(0) != 0, colorMask.get(1) != 0, colorMask.get(2) != 0, colorMask.get(3) != 0);
                }
            }
        } finally {
            uniforms.maskPass(false);
            GL33C.glPolygonOffset(offsetFactor, offsetUnits);
            if (polygonOffset) GL33C.glEnable(GL33C.GL_POLYGON_OFFSET_FILL);
            else GL33C.glDisable(GL33C.GL_POLYGON_OFFSET_FILL);
            RenderSystem.depthMask(depthMask);
            if (cull) RenderSystem.enableCull(); else RenderSystem.disableCull();
            for (int unit = 0; unit < boundTextures.length; unit++) {
                GL33C.glActiveTexture(GL33C.GL_TEXTURE0 + unit);
                GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, boundTextures[unit]);
            }
            GL33C.glActiveTexture(activeTexture);
        }
    }

    private static void drawMeshes(ToonMaterialUniforms uniforms, ModelMaterial[] materials, ByteBuffer meshes,
                                   ByteBuffer morphs, int count, int indexSize, int indexType,
                                   AlphaResolver alphaResolver, boolean outline, boolean mask, boolean bangsDepth) {
        for (int i = 0; i < count; i++) {
            int offset = i * 20;
            if (meshes.get(offset + 16) == 0) continue;
            int id = meshes.getInt(offset);
            var material = materials[id];
            var style = material.toon.style;
            float alpha = Math.max(0, Math.min(1, alphaResolver.resolve(id, meshes.getFloat(offset + 12))));
            if (alpha * style.opacity() <= 0.001f) continue;
            if (mask && style.bangsOpacity() < 1) continue;
            if (bangsDepth && style.bangsOpacity() >= 1) continue;
            boolean edgeEnabled = style.outlineEnabled != null ? style.outlineEnabled : material.toon.edgeEnabled;
            if (outline && (!edgeEnabled || (style.surfaces == null && material.isFacialFeature()) || style.outline() <= 0)) continue;
            if (!outline) {
                boolean doubleSided = style.doubleSided != null ? style.doubleSided : meshes.get(offset + 17) != 0;
                if (doubleSided) RenderSystem.disableCull(); else RenderSystem.enableCull();
            }
            uniforms.bind(material, id, morphs, alpha);
            float bias = ToonMaterialProfile.Style.bounded(style.depthBias, 0, -4, 4);
            if (!outline && bias != 0) {
                GL33C.glEnable(GL33C.GL_POLYGON_OFFSET_FILL);
                GL33C.glPolygonOffset(bias, bias);
            } else GL33C.glDisable(GL33C.GL_POLYGON_OFFSET_FILL);
            long first = (long) meshes.getInt(offset + 4) * indexSize;
            int indices = meshes.getInt(offset + 8);
            if (style.surfaces == null) {
                uniforms.surface(null, 0);
                GL33C.glDrawElements(GL33C.GL_TRIANGLES, indices, indexType, first);
            } else {
                int consumed = 0;
                for (var surface : style.surfaces) {
                    int size = Math.multiplyExact(surface.faces, 3);
                    if (size > indices - consumed) throw new IllegalArgumentException("Surface exceeds PMX slot " + id);
                    uniforms.surface(surface, style.outline());
                    GL33C.glDrawElements(GL33C.GL_TRIANGLES, size, indexType, first + (long) consumed * indexSize);
                    consumed += size;
                }
            }
        }
    }
}
