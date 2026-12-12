package com.shiroha.mmdskin.api;

import com.mojang.blaze3d.systems.RenderSystem;
import com.mojang.blaze3d.vertex.BufferUploader;
import net.minecraft.client.renderer.ShaderInstance;
import org.lwjgl.opengl.GL33C;

/** Saves the caller's GUI state across the custom CPU/GPU model passes. */
final class PreviewGlState {
    private final int program = GL33C.glGetInteger(GL33C.GL_CURRENT_PROGRAM);
    private final int vao = GL33C.glGetInteger(GL33C.GL_VERTEX_ARRAY_BINDING);
    private final int array = GL33C.glGetInteger(GL33C.GL_ARRAY_BUFFER_BINDING);
    private final int element = GL33C.glGetInteger(GL33C.GL_ELEMENT_ARRAY_BUFFER_BINDING);
    private final int drawFbo = GL33C.glGetInteger(GL33C.GL_DRAW_FRAMEBUFFER_BINDING);
    private final int readFbo = GL33C.glGetInteger(GL33C.GL_READ_FRAMEBUFFER_BINDING);
    private final int renderbuffer = GL33C.glGetInteger(GL33C.GL_RENDERBUFFER_BINDING);
    private final int texture = GL33C.glGetInteger(GL33C.GL_ACTIVE_TEXTURE);
    private final int depthFunction = GL33C.glGetInteger(GL33C.GL_DEPTH_FUNC);
    private final int cullFace = GL33C.glGetInteger(GL33C.GL_CULL_FACE_MODE);
    private final int frontFace = GL33C.glGetInteger(GL33C.GL_FRONT_FACE);
    private final int srcRgb = GL33C.glGetInteger(GL33C.GL_BLEND_SRC_RGB);
    private final int dstRgb = GL33C.glGetInteger(GL33C.GL_BLEND_DST_RGB);
    private final int srcAlpha = GL33C.glGetInteger(GL33C.GL_BLEND_SRC_ALPHA);
    private final int dstAlpha = GL33C.glGetInteger(GL33C.GL_BLEND_DST_ALPHA);
    private final int equationRgb = GL33C.glGetInteger(GL33C.GL_BLEND_EQUATION_RGB);
    private final int equationAlpha = GL33C.glGetInteger(GL33C.GL_BLEND_EQUATION_ALPHA);
    private final boolean blend = GL33C.glIsEnabled(GL33C.GL_BLEND);
    private final boolean depth = GL33C.glIsEnabled(GL33C.GL_DEPTH_TEST);
    private final boolean cull = GL33C.glIsEnabled(GL33C.GL_CULL_FACE);
    private final boolean depthMask = GL33C.glGetBoolean(GL33C.GL_DEPTH_WRITEMASK);
    private final int[] viewport = new int[4];
    private final int[] textures = new int[13];
    private final float[] color = RenderSystem.getShaderColor().clone();
    private final ShaderInstance shader = RenderSystem.getShader();

    PreviewGlState() {
        GL33C.glGetIntegerv(GL33C.GL_VIEWPORT, viewport);
        for (int unit = 0; unit < textures.length; unit++) {
            GL33C.glActiveTexture(GL33C.GL_TEXTURE0 + unit);
            textures[unit] = GL33C.glGetInteger(GL33C.GL_TEXTURE_BINDING_2D);
        }
        GL33C.glActiveTexture(texture);
    }

    void restore() {
        BufferUploader.reset();
        GL33C.glBindFramebuffer(GL33C.GL_DRAW_FRAMEBUFFER, drawFbo);
        GL33C.glBindFramebuffer(GL33C.GL_READ_FRAMEBUFFER, readFbo);
        GL33C.glBindRenderbuffer(GL33C.GL_RENDERBUFFER, renderbuffer);
        RenderSystem.viewport(viewport[0], viewport[1], viewport[2], viewport[3]);
        if (blend) RenderSystem.enableBlend(); else RenderSystem.disableBlend();
        if (depth) RenderSystem.enableDepthTest(); else RenderSystem.disableDepthTest();
        if (cull) RenderSystem.enableCull(); else RenderSystem.disableCull();
        RenderSystem.depthMask(depthMask);
        RenderSystem.depthFunc(depthFunction);
        RenderSystem.blendFuncSeparate(srcRgb, dstRgb, srcAlpha, dstAlpha);
        GL33C.glBlendEquationSeparate(equationRgb, equationAlpha);
        GL33C.glCullFace(cullFace);
        GL33C.glFrontFace(frontFace);
        for (int unit = 0; unit < textures.length; unit++) {
            GL33C.glActiveTexture(GL33C.GL_TEXTURE0 + unit);
            GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, textures[unit]);
        }
        RenderSystem.activeTexture(texture);
        GL33C.glActiveTexture(texture);
        RenderSystem.setShaderColor(color[0], color[1], color[2], color[3]);
        if (shader != null) RenderSystem.setShader(() -> shader);
        GL33C.glBindVertexArray(vao);
        GL33C.glBindBuffer(GL33C.GL_ARRAY_BUFFER, array);
        GL33C.glBindBuffer(GL33C.GL_ELEMENT_ARRAY_BUFFER, element);
        GL33C.glUseProgram(program);
    }
}
