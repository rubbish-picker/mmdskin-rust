package com.shiroha.mmdskin.renderer.runtime.model.material;

import com.google.gson.Gson;
import com.shiroha.mmdskin.NativeFunc;
import com.shiroha.mmdskin.renderer.runtime.model.shared.MMDMaterial;
import com.shiroha.mmdskin.renderer.runtime.texture.MMDTextureManager;
import java.nio.file.Path;
import java.util.List;

public final class ToonMaterialLoader {
    private ToonMaterialLoader() {}

    public static void enrich(NativeFunc engine, long model, String directory,
                              MMDMaterial[] materials, List<String> textureKeys) {
        var profile = ToonMaterialProfile.load(Path.of(directory));
        var gson = new Gson();
        var headPose = profile.headBone.isBlank() ? null : new ToonHeadPose(engine, model, profile.headBone);
        for (int index = 0; index < materials.length; index++) {
            var material = materials[index];
            var data = gson.fromJson(engine.GetMaterialRenderInfo(model, index), ToonMaterialData.class);
            if (data == null) throw new IllegalStateException("Missing native material " + index);
            data.style = profile.resolve(material.name, index);
            data.style.kind();
            data.style.normalEncodingId();
            if (data.style.faceNormalFlatten > 0 && headPose == null)
                throw new IllegalArgumentException("faceNormalFlatten requires an explicit headBone");
            data.headPose = headPose;
            data.sphereTexture = acquire(engine.GetMaterialSpTex(model, index), textureKeys);
            data.toonTexture = acquire(engine.GetMaterialToonTex(model, index), textureKeys);
            if (data.style.normalTexture != null && !data.style.normalTexture.isBlank()) {
                data.normalTexture = acquire(ToonMaterialProfile.resolveTexture(Path.of(directory),
                    data.style.normalTexture).toString(), textureKeys);
            }
            material.toon = data;
        }
    }

    private static int acquire(String filename, List<String> textureKeys) {
        if (filename == null || filename.isBlank()) return 0;
        var texture = MMDTextureManager.GetTexture(filename);
        if (texture == null) throw new IllegalStateException("Cannot load material texture: " + filename);
        MMDTextureManager.addRef(filename);
        textureKeys.add(filename);
        return texture.tex;
    }
}
