package com.shiroha.mmdskin.render.material.toon;

import com.google.gson.Gson;
import com.shiroha.mmdskin.bridge.runtime.NativeRenderBackendPort;
import com.shiroha.mmdskin.render.material.ModelMaterial;
import com.shiroha.mmdskin.texture.runtime.TextureRepository;
import java.nio.file.Path;
import java.util.List;

public final class ToonMaterialLoader {
    private ToonMaterialLoader() {}

    public static void enrich(NativeRenderBackendPort engine, long model, String directory,
                              ModelMaterial[] materials, List<String> textureKeys) {
        var profile = ToonMaterialProfile.load(Path.of(directory));
        var gson = new Gson();
        var headPose = profile.headBone.isBlank() ? null : new ToonHeadPose(engine, model, profile.headBone);
        var headPerspective = ToonHeadPerspective.create(engine, model, profile.headPerspective);
        if (headPerspective != null)
            headPerspective.eligibilityTexture(acquire(ToonMaterialProfile.resolveTexture(Path.of(directory),
                    profile.headPerspective.eligibilityTexture).toString(), textureKeys));
        for (int index = 0; index < materials.length; index++) {
            var material = materials[index];
            var data = gson.fromJson(engine.getMaterialRenderInfo(model, index), ToonMaterialData.class);
            if (data == null) throw new IllegalStateException("Missing native material " + index);
            data.style = profile.resolve(material.name, index);
            RampSurface.load(data.style, Path.of(directory), file -> acquire(file, textureKeys));
            data.style.kind();
            data.style.normalEncodingId();
            if (data.style.faceNormalFlatten > 0 && headPose == null)
                throw new IllegalArgumentException("faceNormalFlatten requires an explicit headBone");
            data.headPose = headPose;
            data.headPerspective = headPerspective;
            data.sphereTexture = acquire(engine.getMaterialSphereTexturePath(model, index), textureKeys);
            data.toonTexture = acquire(engine.getMaterialToonTexturePath(model, index), textureKeys);
            if (data.style.normalTexture != null && !data.style.normalTexture.isBlank()) {
                data.normalTexture = acquire(ToonMaterialProfile.resolveTexture(Path.of(directory),
                    data.style.normalTexture).toString(), textureKeys);
            }
            material.toon = data;
        }
    }

    private static int acquire(String filename, List<String> textureKeys) {
        if (filename == null || filename.isBlank()) return 0;
        var texture = TextureRepository.GetTexture(filename);
        if (texture == null) throw new IllegalStateException("Cannot load material texture: " + filename);
        TextureRepository.addRef(filename);
        textureKeys.add(filename);
        return texture.tex;
    }
}
