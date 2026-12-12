package com.shiroha.mmdskin.render.material.toon;

import java.nio.file.Path;
import java.util.function.ToIntFunction;

/** One contiguous range of PMX triangles using an authored toon surface. */
public final class RampSurface {
    public enum Kind { BODY, HAIR, FACE, UNLIT, CRYSTAL }
    public Kind kind;
    public int faces;
    public String diffuse, lightmap, ramp, normal, atlas, detail, coverage, emissionMask;
    public boolean diffuseCoverage;
    public String panelHull;
    transient int panelHullTexture;
    public float gamma = 1, emission, exponent, metallic, nonmetallic;
    transient int[] textures;

    public static void load(ToonMaterialProfile.Style style, Path directory, ToIntFunction<String> acquire) {
        if (style.surfaces == null) return;
        for (var surface : style.surfaces) {
            if (surface.faces < 1 || surface.kind == null || surface.diffuse == null)
                throw new IllegalArgumentException("Invalid toon surface in " + directory);
            String[] paths = {surface.diffuse, surface.lightmap, surface.ramp, surface.normal,
                    surface.atlas, surface.detail, surface.coverage, surface.emissionMask};
            surface.textures = new int[paths.length];
            if (surface.panelHull != null)
                surface.panelHullTexture = acquire.applyAsInt(ToonMaterialProfile.resolveTexture(directory, surface.panelHull).toString());
            for (int i = 0; i < paths.length; i++) {
                if (paths[i] != null)
                    surface.textures[i] = acquire.applyAsInt(ToonMaterialProfile.resolveTexture(directory, paths[i]).toString());
            }
        }
    }
}
