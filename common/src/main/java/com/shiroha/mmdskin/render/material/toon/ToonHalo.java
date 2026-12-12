package com.shiroha.mmdskin.render.material.toon;

import com.shiroha.mmdskin.render.shader.ToonShaderBase;
import static org.lwjgl.opengl.GL33C.*;

/** Add the halo outside the model while retaining the host scene's depth test. */
final class ToonHalo {
    private int program, vao;

    private static int compile(int type, String source) {
        int shader = glCreateShader(type);
        glShaderSource(shader,source);
        glCompileShader(shader);
        if (glGetShaderi(shader,GL_COMPILE_STATUS)==0)
            throw new IllegalStateException(glGetShaderInfoLog(shader));
        return shader;
    }

    private void initialize() {
        int vertex = compile(GL_VERTEX_SHADER,"""
            #version 330 core
            out vec2 uv;
            void main() {
                uv = vec2((gl_VertexID<<1)&2,gl_VertexID&2);
                gl_Position = vec4(uv*2.0-1.0,0,1);
            }
            """);
        int fragment = compile(GL_FRAGMENT_SHADER,ToonShaderBase.withBloom("shader/toon_halo.frag.glsl"));
        program = glCreateProgram();
        glAttachShader(program,vertex);
        glAttachShader(program,fragment);
        glLinkProgram(program);
        glDeleteShader(vertex);
        glDeleteShader(fragment);
        if (glGetProgrami(program,GL_LINK_STATUS)==0)
            throw new IllegalStateException(glGetProgramInfoLog(program));
        vao = glGenVertexArrays();
        glUseProgram(program);
        glUniform1i(glGetUniformLocation(program,"SurfaceBloom"),10);
    }

    public void draw() {
        int previous = glGetInteger(GL_CURRENT_PROGRAM), array = glGetInteger(GL_VERTEX_ARRAY_BINDING);
        boolean blend = glIsEnabled(GL_BLEND), cull = glIsEnabled(GL_CULL_FACE);
        boolean write = glGetBoolean(GL_DEPTH_WRITEMASK);
        int src = glGetInteger(GL_BLEND_SRC_RGB), dst = glGetInteger(GL_BLEND_DST_RGB);
        int srcAlpha = glGetInteger(GL_BLEND_SRC_ALPHA), dstAlpha = glGetInteger(GL_BLEND_DST_ALPHA);
        try {
            if (program == 0) initialize();
            glUseProgram(program);
            glBindVertexArray(vao);
            glDisable(GL_CULL_FACE);
            glEnable(GL_BLEND);
            glBlendFuncSeparate(GL_ONE,GL_ONE,GL_ZERO,GL_ONE);
            glDepthMask(false);
            glDrawArrays(GL_TRIANGLES,0,3);
        } finally {
            glDepthMask(write);
            glBlendFuncSeparate(src,dst,srcAlpha,dstAlpha);
            if (!blend) glDisable(GL_BLEND);
            if (cull) glEnable(GL_CULL_FACE);
            glBindVertexArray(array);
            glUseProgram(previous);
        }
    }

    public void dispose() {
        if (vao != 0) glDeleteVertexArrays(vao);
        if (program != 0) glDeleteProgram(program);
        vao = program = 0;
    }
}
