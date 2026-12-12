package com.shiroha.mmdskin.renderer.runtime.model.material;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import java.nio.*;
import java.nio.file.*;
import java.nio.charset.StandardCharsets;
import static org.junit.jupiter.api.Assertions.*;

class ToonMaterialProfileTest {
    @TempDir Path directory;

    @Test void resolvesUnicodeNamesAndIndexOverrides() throws Exception {
        Files.writeString(directory.resolve("rendering.json"), """
            {"version":1,"materials":{"顔":{"type":"face"},"#2":{"type":"eye"}}}
            """, StandardCharsets.UTF_8);
        var profile = ToonMaterialProfile.load(directory);
        assertEquals(1, profile.resolve("顔", 0).kind());
        assertEquals(5, profile.resolve("顔", 2).kind());
        assertEquals(0, profile.resolve("unknown", 3).kind());
        assertEquals(0, profile.resolve("顔", 2).outline());
    }

    @Test void rejectsUnsupportedProfilesAndEscapingTexturePaths() throws Exception {
        Files.writeString(directory.resolve("rendering.json"), "{\"version\":2}", StandardCharsets.UTF_8);
        assertThrows(IllegalArgumentException.class, () -> ToonMaterialProfile.load(directory));
        assertThrows(IllegalArgumentException.class, () -> ToonMaterialProfile.resolveTexture(directory, "../outside.png"));
        assertEquals(directory.resolve("tex/body.png"), ToonMaterialProfile.resolveTexture(directory, "tex\\body.png"));
    }

    @Test void preservesMaterialAndTextureMorphOffsets() {
        var data = ByteBuffer.allocate(448).order(ByteOrder.LITTLE_ENDIAN);
        for (int material = 0; material < 2; material++) {
            for (int component = 0; component < 28; component++) data.putFloat(material * 224 + component * 4, 1);
        }
        data.putFloat(224 + 3 * 4, 0.4f);
        data.putFloat(224 + 31 * 4, 0.1f);
        data.putFloat(224 + 16 * 4, 0.7f);
        data.putFloat(224 + 44 * 4, 0.2f);
        assertEquals(0.3f, ToonMaterialData.morph(0.5f, data, 1, 3), 0.00001f);
        assertEquals(0.9f, ToonMaterialData.morph(1, data, 1, 16), 0.00001f);
        assertEquals(0.5f, ToonMaterialData.morph(0.5f, data, 0, 3));
    }

    @Test void faceColorsRequireThreeFiniteNormalizedComponents() {
        assertThrows(IllegalArgumentException.class, () -> ToonMaterialProfile.Style.color(new float[]{1, 1}, "faceSkinColor"));
        assertThrows(IllegalArgumentException.class, () -> ToonMaterialProfile.Style.color(new float[]{1, Float.NaN, 1}, "faceSkinColor"));
        assertThrows(IllegalArgumentException.class, () -> ToonMaterialProfile.Style.color(new float[]{1, 1.2f, 1}, "faceShadowColor"));
        assertArrayEquals(new float[]{.97f, .89f, .86f},
            ToonMaterialProfile.Style.color(new float[]{.97f, .89f, .86f}, "faceSkinColor"));
    }
}
