package com.shiroha.mmdskin.render.material.toon;

import com.shiroha.mmdskin.render.material.ModelMaterial;
import org.lwjgl.opengl.GL33C;
import java.nio.ByteBuffer;
import java.nio.FloatBuffer;
import java.util.HashMap;
import java.util.Map;

/** Uniform locations belong to a program; resolve once, never once per draw. */
public final class ToonMaterialUniforms {
    private final Map<String, Integer> locations = new HashMap<>();
    private boolean panelPose;
    private final float[] viewRowZ = {0, 0, 1, 0};
    public void panelPose(boolean value) { panelPose = value; }
    public void modelView(FloatBuffer matrix) {
        viewRowZ[0] = matrix.get(2); viewRowZ[1] = matrix.get(6);
        viewRowZ[2] = matrix.get(10); viewRowZ[3] = matrix.get(14);
    }
    public void headPerspectiveDepth(ToonHeadPerspective perspective) {
        scalar("HeadPerspectiveNearDepth", perspective == null ? 0 : perspective.minimumDepth(viewRowZ));
    }

    public ToonMaterialUniforms(int program) {
        for (String name : new String[]{"HasBaseTexture", "SphereTexture", "ToonTexture", "NormalTexture",
            "HasToonTexture", "HasNormalTexture", "SphereMode", "MaterialDiffuse", "MaterialSpecular",
            "MaterialShininess", "MaterialKind", "MaterialShadow", "MaterialSpecularStrength",
            "SphereStrength", "ToonStrength", "NormalStrength", "NormalGreenSign", "MaterialEdge",
            "MaterialOutlineScale", "TransparencyPass", "ViewportSize", "TextureTint", "TextureAdd", "NormalEncoding",
            "SphereTint", "SphereAdd", "ToonTint", "ToonAdd", "MaskPass", "FaceMask", "HasFaceMask",
            "ViewportOrigin", "BangsOpacity", "EyeShadeStrength", "BangsReveal", "MaterialCelLevels",
            "CelThreshold", "FaceNormalFlatten", "HeadForward", "MaterialRimStrength",
            "RimDepth", "HasRimDepth", "RimWidthPixels", "RimDepthThreshold",
            "FaceTextureSoftening", "FaceSkinColor", "HasFaceShadowColor", "FaceShadowColor",
            "CelSoftness", "HasMaterialShadowColor", "MaterialShadowColor", "BaseColorTint",
            "HasMaterialOutlineColor", "MaterialOutlineColor", "OutlineTextureMix",
            "HairSpecularShift", "HairSpecularPower", "BaseColorContrast", "SurfaceKind", "SurfaceAtlas",
            "SurfaceDetail", "SurfaceCoverage", "EmissionMask", "CoverageMode", "SurfaceGamma",
            "SurfaceSpec", "SurfaceEmission", "HullWidth", "SurfaceBloom", "HasPanelHull", "PanelHull",
            "IsFloorReflection", "ReflectionFloor", "ReflectionStrength", "ReflectionModelScale",
            "ReflectionFadeHeight", "ReflectionOpacity",
            "HeadPerspectiveTanHalfFov", "HeadPerspectiveWeight", "HeadPerspectiveOrigin",
            "HeadPerspectiveCenter", "HeadPerspectiveUp", "HeadPerspectiveRegion", "HeadPerspectiveEligibility",
            "HeadPerspectiveNearDepth"}) {
            locations.put(name, GL33C.glGetUniformLocation(program, name));
        }
    }

    private int at(String name) { return locations.get(name); }
    private void scalar(String name, float value) { GL33C.glUniform1f(at(name), value); }
    private void integer(String name, int value) { GL33C.glUniform1i(at(name), value); }

    public void transparencyPass(int pass) { integer("TransparencyPass", pass); }
    public void reflection(boolean active, float floor, float strength) {
        integer("IsFloorReflection", active ? 1 : 0);
        scalar("ReflectionFloor", floor);
        scalar("ReflectionStrength", strength);
        scalar("ReflectionModelScale", com.shiroha.mmdskin.api.CharacterPreviewApi.reflectionModelScale());
        scalar("ReflectionFadeHeight", com.shiroha.mmdskin.api.CharacterPreviewApi.reflectionFadeHeight());
        scalar("ReflectionOpacity", com.shiroha.mmdskin.api.CharacterPreviewApi.reflectionOpacity());
    }
    public void surface(RampSurface surface, float width) {
        integer("SurfaceKind", surface == null ? 0 : 1 + surface.kind.ordinal());
        if (surface == null) return;
        boolean panelHull = panelPose && surface.panelHullTexture != 0;
        integer("HasPanelHull", panelHull ? 1 : 0);
        if (panelHull) {
            integer("PanelHull", 11);
            GL33C.glActiveTexture(GL33C.GL_TEXTURE11);
            GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, surface.panelHullTexture);
        }
        scalar("HullWidth", width * .0625f);
        scalar("SurfaceGamma", surface.gamma);
        scalar("SurfaceEmission", surface.emission);
        GL33C.glUniform3f(at("SurfaceSpec"), surface.exponent, surface.metallic, surface.nonmetallic);
        integer("CoverageMode", surface.coverage != null ? 2 : surface.diffuseCoverage ? 1 : 0);
        integer("SurfaceAtlas", 6);
        integer("SurfaceDetail", 7);
        integer("SurfaceCoverage", 8);
        integer("EmissionMask", 9);
        for (int i = 0; i < surface.textures.length; i++) {
            GL33C.glActiveTexture(GL33C.GL_TEXTURE0 + (i >= 4 ? i + 2 : i));
            GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, surface.textures[i]);
        }
    }
    public void viewport(int width, int height) { GL33C.glUniform2f(at("ViewportSize"), width, height); }
    public void maskPass(boolean mask) { integer("MaskPass", mask ? 1 : 0); }
    public void rimDepthPass() { integer("MaskPass", 2); }
    public void bloomPass() { integer("MaskPass", 3); }
    public void bloomTexture() { integer("SurfaceBloom", 10); }
    public void rimDepth(boolean enabled) {
        integer("RimDepth", 5); integer("HasRimDepth", enabled ? 1 : 0);
    }
    public void faceMask(boolean enabled, int x, int y) {
        integer("FaceMask", 4); integer("HasFaceMask", enabled ? 1 : 0);
        GL33C.glUniform2f(at("ViewportOrigin"), x, y);
    }

    private void textureMorph(String multiply, String add, ByteBuffer morphs, int index, int component) {
        if (morphs != null && index >= 0 && (index + 1) * 224 <= morphs.capacity()) {
            int m = index * 224 + component * 4;
            int a = m + 112;
            GL33C.glUniform4f(at(multiply), morphs.getFloat(m), morphs.getFloat(m + 4),
                morphs.getFloat(m + 8), morphs.getFloat(m + 12));
            GL33C.glUniform4f(at(add), morphs.getFloat(a), morphs.getFloat(a + 4),
                morphs.getFloat(a + 8), morphs.getFloat(a + 12));
        } else {
            GL33C.glUniform4f(at(multiply), 1, 1, 1, 1);
            GL33C.glUniform4f(at(add), 0, 0, 0, 0);
        }
    }

    public void bind(ModelMaterial material, int index, ByteBuffer morphs, float alpha) {
        var data = material.toon;
        var style = data.style;
        integer("HasBaseTexture", material.tex == 0 ? 0 : 1);
        GL33C.glUniform4f(at("MaterialDiffuse"),
            ToonMaterialData.morph(data.diffuse[0], morphs, index, 0),
            ToonMaterialData.morph(data.diffuse[1], morphs, index, 1),
            ToonMaterialData.morph(data.diffuse[2], morphs, index, 2), alpha * style.opacity());
        GL33C.glUniform3f(at("MaterialSpecular"),
            ToonMaterialData.morph(data.specular[0], morphs, index, 4),
            ToonMaterialData.morph(data.specular[1], morphs, index, 5),
            ToonMaterialData.morph(data.specular[2], morphs, index, 6));
        scalar("MaterialShininess", ToonMaterialData.morph(data.shininess, morphs, index, 7));
        GL33C.glUniform4f(at("MaterialEdge"),
            ToonMaterialData.morph(data.edgeColor[0], morphs, index, 11),
            ToonMaterialData.morph(data.edgeColor[1], morphs, index, 12),
            ToonMaterialData.morph(data.edgeColor[2], morphs, index, 13),
            ToonMaterialData.morph(data.edgeColor[3], morphs, index, 14));
        scalar("MaterialOutlineScale", Math.max(0, Math.min(3,
            ToonMaterialData.morph(data.edgeScale, morphs, index, 15))) * style.outline());
        integer("HasMaterialOutlineColor", style.outlineColor == null ? 0 : 1);
        if (style.outlineColor != null) {
            float[] ink = ToonMaterialProfile.Style.color(style.outlineColor, "outlineColor");
            GL33C.glUniform3f(at("MaterialOutlineColor"), ink[0], ink[1], ink[2]);
        }
        scalar("OutlineTextureMix", ToonMaterialProfile.Style.bounded(style.outlineTextureMix, 0, 0, 1));
        textureMorph("TextureTint", "TextureAdd", morphs, index, 16);
        textureMorph("SphereTint", "SphereAdd", morphs, index, 20);
        textureMorph("ToonTint", "ToonAdd", morphs, index, 24);
        integer("MaterialKind", style.kind());
        float[] tint = ToonMaterialProfile.Style.color(style.baseColorTint, "baseColorTint", 2);
        GL33C.glUniform3f(at("BaseColorTint"), tint[0], tint[1], tint[2]);
        scalar("BaseColorContrast", ToonMaterialProfile.Style.bounded(style.baseColorContrast, 1, 0, 2));
        scalar("BangsOpacity", style.bangsOpacity());
        scalar("EyeShadeStrength", ToonMaterialProfile.Style.bounded(style.eyeShadeStrength, 0, 0, 0.5f));
        scalar("BangsReveal", ToonMaterialProfile.Style.bounded(style.bangsReveal, 0, 0, 1));
        integer("MaterialCelLevels", style.celLevels == 0 ? 0 : Math.max(2, Math.min(5, style.celLevels)));
        scalar("CelThreshold", ToonMaterialProfile.Style.bounded(style.celThreshold, .3f, -.9f, .9f));
        scalar("CelSoftness", ToonMaterialProfile.Style.bounded(style.celSoftness, 0, 0, .3f));
        integer("HasMaterialShadowColor", style.shadowColor == null ? 0 : 1);
        if (style.shadowColor != null) {
            float[] shadow = ToonMaterialProfile.Style.color(style.shadowColor, "shadowColor");
            GL33C.glUniform3f(at("MaterialShadowColor"), shadow[0], shadow[1], shadow[2]);
        }
        scalar("FaceNormalFlatten", ToonMaterialProfile.Style.bounded(style.faceNormalFlatten, 0, 0, 1));
        scalar("FaceTextureSoftening", ToonMaterialProfile.Style.bounded(style.faceTextureSoftening, 0, 0, 1));
        float[] skinColor = ToonMaterialProfile.Style.color(style.faceSkinColor, "faceSkinColor");
        GL33C.glUniform3f(at("FaceSkinColor"), skinColor[0], skinColor[1], skinColor[2]);
        integer("HasFaceShadowColor", style.faceShadowColor == null ? 0 : 1);
        if (style.faceShadowColor != null) {
            float[] shadow = ToonMaterialProfile.Style.color(style.faceShadowColor, "faceShadowColor");
            GL33C.glUniform3f(at("FaceShadowColor"), shadow[0], shadow[1], shadow[2]);
        }
        scalar("MaterialRimStrength", style.rim());
        scalar("RimWidthPixels", ToonMaterialProfile.Style.bounded(style.rimWidthPixels, 2, 0, 8));
        scalar("RimDepthThreshold", ToonMaterialProfile.Style.bounded(style.rimDepthThreshold, .02f, .001f, 1));
        var head = data.headPose;
        GL33C.glUniform3f(at("HeadForward"), head == null ? 0 : head.x, head == null ? 0 : head.y, head == null ? 1 : head.z);
        var projection = data.headPerspective;
        scalar("HeadPerspectiveTanHalfFov", projection == null ? 0
                : (float) Math.tan(Math.toRadians(projection.settings.equivalentFov) / 2));
        scalar("HeadPerspectiveWeight", ToonMaterialProfile.Style.bounded(style.headPerspectiveWeight, 1, 0, 1));
        if (projection != null) {
            integer("HeadPerspectiveEligibility", 12);
            GL33C.glActiveTexture(GL33C.GL_TEXTURE12);
            GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, projection.eligibilityTexture);
            GL33C.glUniform3f(at("HeadPerspectiveOrigin"), projection.originX, projection.originY, projection.originZ);
            GL33C.glUniform3f(at("HeadPerspectiveCenter"), projection.centerX, projection.centerY, projection.centerZ);
            GL33C.glUniform3f(at("HeadPerspectiveUp"), projection.upX, projection.upY, projection.upZ);
            var region = projection.settings;
            GL33C.glUniform4f(at("HeadPerspectiveRegion"), region.transitionStart, region.transitionEnd, region.radiusStart, region.radiusEnd);
        }
        scalar("MaterialShadow", style.shadow());
        scalar("MaterialSpecularStrength", style.specular());
        scalar("HairSpecularShift", ToonMaterialProfile.Style.bounded(style.hairSpecularShift, .15f, -1, 1));
        scalar("HairSpecularPower", ToonMaterialProfile.Style.bounded(style.hairSpecularPower, 96, 8, 256));
        scalar("SphereStrength", ToonMaterialProfile.Style.bounded(style.sphereStrength, 1, 0, 2));
        scalar("ToonStrength", ToonMaterialProfile.Style.bounded(style.toonStrength, 1, 0, 1));
        scalar("NormalStrength", ToonMaterialProfile.Style.bounded(style.normalStrength, 0.35f, 0, 2));
        scalar("NormalGreenSign", style.normalGreenSign < 0 ? -1 : 1);
        integer("NormalEncoding", style.normalEncodingId());
        integer("SphereMode", data.sphereTexture == 0 ? 0 : data.sphereMode);
        integer("HasToonTexture", data.toonTexture == 0 ? 0 : 1);
        integer("HasNormalTexture", data.normalTexture == 0 ? 0 : 1);
        integer("SphereTexture", 1); integer("ToonTexture", 2); integer("NormalTexture", 3);
        // The draw owner restores all four bindings and the active unit once per pass.
        GL33C.glActiveTexture(GL33C.GL_TEXTURE0);
        GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, material.tex);
        GL33C.glActiveTexture(GL33C.GL_TEXTURE1);
        GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, data.sphereTexture);
        GL33C.glActiveTexture(GL33C.GL_TEXTURE2);
        GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, data.toonTexture);
        GL33C.glActiveTexture(GL33C.GL_TEXTURE3);
        GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, data.normalTexture);
    }
}
