package com.shiroha.mmdskin.render.shader;

import com.shiroha.mmdskin.util.AssetsUtil;

/**
 * CPU 蒙皮版本的 Toon 着色器。
 */
public class ToonShaderCpu extends ToonShaderBase {

    private static final String MAIN_VERTEX_SHADER =
            withHeadPerspective("shader/toon_main_body.vert.glsl");

    private static final String OUTLINE_VERTEX_SHADER =
            withHeadPerspective("shader/toon_outline_body.vert.glsl");

    public static String withHeadPerspective(String path) {
        return AssetsUtil.getAssetsAsString(path).replace("void main() {",
                AssetsUtil.getAssetsAsString("shader/toon_head_perspective.glsl") + "\nvoid main() {");
    }

    @Override
    protected String getMainVertexShader() {
        return MAIN_VERTEX_SHADER;
    }

    @Override
    protected String getOutlineVertexShader() {
        return OUTLINE_VERTEX_SHADER;
    }

    @Override
    protected void onInitialized() {

    }

    @Override
    protected String getShaderName() {
        return "ToonShaderCpu";
    }
}
