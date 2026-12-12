package com.shiroha.mmdskin.render.material.toon;

import org.lwjgl.opengl.GL33C;
import org.lwjgl.system.MemoryStack;
import java.nio.ByteBuffer;

/** Nearest opaque surface classification and depth, isolated from Minecraft/Iris attachments. */
public final class ToonFaceMask {
    private final boolean bloom;
    public ToonFaceMask() { this(false); }
    public ToonFaceMask(boolean bloom) { this.bloom = bloom; }
    public void buildMipmaps() { GL33C.glGenerateMipmap(GL33C.GL_TEXTURE_2D); }
    private int framebuffer, texture, depth, width, height;
    public boolean enabled;

    public void bind() {
        bind(4);
    }

    public void bind(int unit) {
        GL33C.glActiveTexture(GL33C.GL_TEXTURE0 + unit);
        GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, enabled ? texture : 0);
    }

    public void render(int w, int h, Runnable draw) {
        render(w, h, 1, draw);
    }

    public void render(int w, int h, float backgroundDepth, Runnable draw) {
        int previousFbo = GL33C.glGetInteger(GL33C.GL_DRAW_FRAMEBUFFER_BINDING);
        int previousRenderbuffer = GL33C.glGetInteger(GL33C.GL_RENDERBUFFER_BINDING);
        boolean blend = GL33C.glIsEnabled(GL33C.GL_BLEND);
        boolean scissor = GL33C.glIsEnabled(GL33C.GL_SCISSOR_TEST);
        boolean depthTest = GL33C.glIsEnabled(GL33C.GL_DEPTH_TEST);
        boolean depthMask = GL33C.glGetBoolean(GL33C.GL_DEPTH_WRITEMASK);
        int depthFunc = GL33C.glGetInteger(GL33C.GL_DEPTH_FUNC);
        int active = GL33C.glGetInteger(GL33C.GL_ACTIVE_TEXTURE);
        GL33C.glActiveTexture(GL33C.GL_TEXTURE4);
        int bound = GL33C.glGetInteger(GL33C.GL_TEXTURE_BINDING_2D);
        try (var stack = MemoryStack.stackPush()) {
            var viewport = stack.mallocInt(4);
            GL33C.glGetIntegerv(GL33C.GL_VIEWPORT, viewport);
            try {
                if (w != width || h != height || framebuffer == 0) allocate(w, h);
                GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, 0);
                GL33C.glBindFramebuffer(GL33C.GL_DRAW_FRAMEBUFFER, framebuffer);
                GL33C.glViewport(0, 0, w, h);
                GL33C.glDisable(GL33C.GL_BLEND);
                GL33C.glDisable(GL33C.GL_SCISSOR_TEST);
                GL33C.glEnable(GL33C.GL_DEPTH_TEST);
                GL33C.glDepthFunc(GL33C.GL_LEQUAL);
                GL33C.glDepthMask(true);
                GL33C.glClearBufferfv(GL33C.GL_COLOR, 0, new float[]{0, backgroundDepth, 0, 0});
                GL33C.glClearBufferfv(GL33C.GL_DEPTH, 0, new float[]{1});
                draw.run();
            } finally {
                GL33C.glBindFramebuffer(GL33C.GL_DRAW_FRAMEBUFFER, previousFbo);
                GL33C.glBindRenderbuffer(GL33C.GL_RENDERBUFFER, previousRenderbuffer);
                GL33C.glViewport(viewport.get(0), viewport.get(1), viewport.get(2), viewport.get(3));
                if (blend) GL33C.glEnable(GL33C.GL_BLEND); else GL33C.glDisable(GL33C.GL_BLEND);
                if (scissor) GL33C.glEnable(GL33C.GL_SCISSOR_TEST); else GL33C.glDisable(GL33C.GL_SCISSOR_TEST);
                if (depthTest) GL33C.glEnable(GL33C.GL_DEPTH_TEST); else GL33C.glDisable(GL33C.GL_DEPTH_TEST);
                GL33C.glDepthMask(depthMask); GL33C.glDepthFunc(depthFunc);
                GL33C.glActiveTexture(GL33C.GL_TEXTURE4);
                GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, bound);
                GL33C.glActiveTexture(active);
            }
        }
    }

    private void allocate(int w, int h) {
        dispose();
        framebuffer = GL33C.glGenFramebuffers(); texture = GL33C.glGenTextures(); depth = GL33C.glGenRenderbuffers();
        GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, texture);
        GL33C.glTexImage2D(GL33C.GL_TEXTURE_2D, 0, bloom ? GL33C.GL_RGBA16F : GL33C.GL_RG32F,
                w, h, 0, bloom ? GL33C.GL_RGBA : GL33C.GL_RG, GL33C.GL_FLOAT, (ByteBuffer) null);
        GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_MIN_FILTER, bloom ? GL33C.GL_LINEAR_MIPMAP_LINEAR : GL33C.GL_NEAREST);
        GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_MAG_FILTER, bloom ? GL33C.GL_LINEAR : GL33C.GL_NEAREST);
        GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_WRAP_S, GL33C.GL_CLAMP_TO_EDGE);
        GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_WRAP_T, GL33C.GL_CLAMP_TO_EDGE);
        GL33C.glBindRenderbuffer(GL33C.GL_RENDERBUFFER, depth);
        GL33C.glRenderbufferStorage(GL33C.GL_RENDERBUFFER, GL33C.GL_DEPTH_COMPONENT24, w, h);
        GL33C.glBindFramebuffer(GL33C.GL_DRAW_FRAMEBUFFER, framebuffer);
        GL33C.glFramebufferTexture2D(GL33C.GL_DRAW_FRAMEBUFFER, GL33C.GL_COLOR_ATTACHMENT0, GL33C.GL_TEXTURE_2D, texture, 0);
        GL33C.glFramebufferRenderbuffer(GL33C.GL_DRAW_FRAMEBUFFER, GL33C.GL_DEPTH_ATTACHMENT, GL33C.GL_RENDERBUFFER, depth);
        GL33C.glDrawBuffer(GL33C.GL_COLOR_ATTACHMENT0);
        if (GL33C.glCheckFramebufferStatus(GL33C.GL_DRAW_FRAMEBUFFER) != GL33C.GL_FRAMEBUFFER_COMPLETE) {
            throw new IllegalStateException("Cannot create toon face mask framebuffer");
        }
        width = w; height = h;
    }

    public void dispose() {
        if (framebuffer != 0) GL33C.glDeleteFramebuffers(framebuffer);
        if (texture != 0) GL33C.glDeleteTextures(texture);
        if (depth != 0) GL33C.glDeleteRenderbuffers(depth);
        framebuffer = texture = depth = width = height = 0;
    }
}
