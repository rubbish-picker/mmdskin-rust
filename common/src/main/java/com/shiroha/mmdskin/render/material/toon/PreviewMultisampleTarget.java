package com.shiroha.mmdskin.render.material.toon;

import org.lwjgl.opengl.GL33C;
import org.lwjgl.system.MemoryStack;

/** Multisample coverage for isolated GUI models; does not alter the world's framebuffer. */
public final class PreviewMultisampleTarget {
    private int framebuffer, color, depth, width, height;

    public Scope begin() {
        try (var stack = MemoryStack.stackPush()) {
            var viewport = stack.mallocInt(4);
            GL33C.glGetIntegerv(GL33C.GL_VIEWPORT, viewport);
            int read = GL33C.glGetInteger(GL33C.GL_READ_FRAMEBUFFER_BINDING);
            int draw = GL33C.glGetInteger(GL33C.GL_DRAW_FRAMEBUFFER_BINDING);
            int renderbuffer = GL33C.glGetInteger(GL33C.GL_RENDERBUFFER_BINDING);
            boolean multisample = GL33C.glIsEnabled(GL33C.GL_MULTISAMPLE);
            boolean scissor = GL33C.glIsEnabled(GL33C.GL_SCISSOR_TEST);
            boolean depthMask = GL33C.glGetBoolean(GL33C.GL_DEPTH_WRITEMASK);
            int x = viewport.get(0), y = viewport.get(1), w = viewport.get(2), h = viewport.get(3);
            allocate(w, h);
            GL33C.glDisable(GL33C.GL_SCISSOR_TEST);
            GL33C.glBindFramebuffer(GL33C.GL_READ_FRAMEBUFFER, draw);
            GL33C.glBindFramebuffer(GL33C.GL_DRAW_FRAMEBUFFER, framebuffer);
            GL33C.glBlitFramebuffer(x, y, x + w, y + h, 0, 0, w, h,
                    GL33C.GL_COLOR_BUFFER_BIT, GL33C.GL_NEAREST);
            GL33C.glViewport(0, 0, w, h);
            GL33C.glEnable(GL33C.GL_MULTISAMPLE);
            GL33C.glDepthMask(true);
            GL33C.glClearBufferfv(GL33C.GL_DEPTH, 0, new float[]{1});
            GL33C.glDepthMask(depthMask);
            if (scissor) GL33C.glEnable(GL33C.GL_SCISSOR_TEST);
            return new Scope(read, draw, renderbuffer, x, y, w, h, multisample, scissor);
        }
    }

    private void allocate(int w, int h) {
        if (framebuffer != 0 && width == w && height == h) return;
        dispose();
        int samples = Math.min(8, GL33C.glGetInteger(GL33C.GL_MAX_SAMPLES));
        if (samples < 2) throw new IllegalStateException("Multisample model preview requires at least two samples");
        framebuffer = GL33C.glGenFramebuffers();
        color = GL33C.glGenRenderbuffers(); depth = GL33C.glGenRenderbuffers();
        GL33C.glBindFramebuffer(GL33C.GL_DRAW_FRAMEBUFFER, framebuffer);
        GL33C.glBindRenderbuffer(GL33C.GL_RENDERBUFFER, color);
        GL33C.glRenderbufferStorageMultisample(GL33C.GL_RENDERBUFFER, samples, GL33C.GL_RGBA8, w, h);
        GL33C.glFramebufferRenderbuffer(GL33C.GL_DRAW_FRAMEBUFFER, GL33C.GL_COLOR_ATTACHMENT0, GL33C.GL_RENDERBUFFER, color);
        GL33C.glBindRenderbuffer(GL33C.GL_RENDERBUFFER, depth);
        GL33C.glRenderbufferStorageMultisample(GL33C.GL_RENDERBUFFER, samples, GL33C.GL_DEPTH_COMPONENT24, w, h);
        GL33C.glFramebufferRenderbuffer(GL33C.GL_DRAW_FRAMEBUFFER, GL33C.GL_DEPTH_ATTACHMENT, GL33C.GL_RENDERBUFFER, depth);
        GL33C.glDrawBuffer(GL33C.GL_COLOR_ATTACHMENT0);
        if (GL33C.glCheckFramebufferStatus(GL33C.GL_DRAW_FRAMEBUFFER) != GL33C.GL_FRAMEBUFFER_COMPLETE)
            throw new IllegalStateException("Incomplete multisample model preview framebuffer");
        width = w; height = h;
    }

    public void dispose() {
        if (framebuffer != 0) GL33C.glDeleteFramebuffers(framebuffer);
        if (color != 0) GL33C.glDeleteRenderbuffers(color);
        if (depth != 0) GL33C.glDeleteRenderbuffers(depth);
        framebuffer = color = depth = width = height = 0;
    }

    public final class Scope implements AutoCloseable {
        private final int read, draw, renderbuffer, x, y, w, h;
        private final boolean multisample, scissor;
        private Scope(int read, int draw, int renderbuffer, int x, int y, int w, int h,
                      boolean multisample, boolean scissor) {
            this.read = read; this.draw = draw; this.renderbuffer = renderbuffer;
            this.x = x; this.y = y; this.w = w; this.h = h;
            this.multisample = multisample; this.scissor = scissor;
        }
        @Override public void close() {
            GL33C.glDisable(GL33C.GL_SCISSOR_TEST);
            GL33C.glBindFramebuffer(GL33C.GL_READ_FRAMEBUFFER, framebuffer);
            GL33C.glBindFramebuffer(GL33C.GL_DRAW_FRAMEBUFFER, draw);
            GL33C.glBlitFramebuffer(0, 0, w, h, x, y, x + w, y + h,
                    GL33C.GL_COLOR_BUFFER_BIT, GL33C.GL_NEAREST);
            GL33C.glBindFramebuffer(GL33C.GL_READ_FRAMEBUFFER, read);
            GL33C.glBindFramebuffer(GL33C.GL_DRAW_FRAMEBUFFER, draw);
            GL33C.glBindRenderbuffer(GL33C.GL_RENDERBUFFER, renderbuffer);
            GL33C.glViewport(x, y, w, h);
            if (multisample) GL33C.glEnable(GL33C.GL_MULTISAMPLE); else GL33C.glDisable(GL33C.GL_MULTISAMPLE);
            if (scissor) GL33C.glEnable(GL33C.GL_SCISSOR_TEST); else GL33C.glDisable(GL33C.GL_SCISSOR_TEST);
        }
    }
}
