package com.shiroha.mmdskin.render.material.toon;

import com.google.gson.Gson;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.LinkedHashMap;
import java.util.Map;

/** Optional, model-owned art direction. Keys are exact PMX material names or #indices. */
public final class ToonMaterialProfile {
    public int version = 1;
    public String headBone = "";
    public HeadPerspective headPerspective;
    public Map<String, Style> materials = new LinkedHashMap<>();

    public static ToonMaterialProfile load(Path directory) {
        Path file = directory.resolve("rendering.json");
        if (!Files.exists(file)) return new ToonMaterialProfile();
        try (var reader = Files.newBufferedReader(file, StandardCharsets.UTF_8)) {
            ToonMaterialProfile profile = new Gson().fromJson(reader, ToonMaterialProfile.class);
            if (profile == null || profile.version != 1 || profile.materials == null) {
                throw new IllegalArgumentException("Unsupported rendering.json: " + file);
            }
            return profile;
        } catch (IOException e) {
            throw new IllegalStateException("Cannot read material profile: " + file, e);
        }
    }

    public Style resolve(String name, int index) {
        Style style = materials.get("#" + index);
        if (style == null) style = materials.get(name);
        return style == null ? new Style() : style;
    }

    public static Path resolveTexture(Path directory, String relativePath) {
        Path root = directory.toAbsolutePath().normalize();
        Path resolved = root.resolve(relativePath.replace('\\', '/')).normalize();
        if (!resolved.startsWith(root)) throw new IllegalArgumentException("Texture must stay inside model directory");
        return resolved;
    }

    /** Optional projection settings, in native PMX units and head-local axes. */
    public static final class HeadPerspective {
        public String bone = "";
        public String eligibilityTexture = "";
        public int vertexCount;
        public float equivalentFov = 50;
        public float[] centerOffset = {0, 0, 0};
        public float transitionStart = -3;
        public float transitionEnd = -1.25f;
        public float radiusStart = 4;
        public float radiusEnd = 6;
        public float[][] clipHull;

        public boolean enabled() {
            if (!Float.isFinite(equivalentFov) || equivalentFov < 0 || equivalentFov >= 175)
                throw new IllegalArgumentException("headPerspective.equivalentFov must be in [0, 175)");
            return equivalentFov > 0;
        }

        public void validate() {
            enabled();
            if (bone == null || bone.isBlank())
                throw new IllegalArgumentException("headPerspective requires an explicit bone");
            if (eligibilityTexture == null || eligibilityTexture.isBlank() || vertexCount <= 0)
                throw new IllegalArgumentException("headPerspective requires an eligibilityTexture and vertexCount");
            if (centerOffset == null || centerOffset.length != 3)
                throw new IllegalArgumentException("headPerspective.centerOffset requires three native PMX coordinates");
            for (float value : centerOffset) if (!Float.isFinite(value))
                throw new IllegalArgumentException("headPerspective.centerOffset must be finite");
            if (!Float.isFinite(transitionStart) || !Float.isFinite(transitionEnd) || transitionStart >= transitionEnd
                    || !Float.isFinite(radiusStart) || !Float.isFinite(radiusEnd) || radiusStart < 0 || radiusStart >= radiusEnd)
                throw new IllegalArgumentException("headPerspective transition and radius ranges must be finite and increasing");
            if (clipHull == null || clipHull.length == 0)
                throw new IllegalArgumentException("headPerspective requires a head-local clipHull");
            for (float[] point : clipHull) {
                if (point == null || point.length != 3)
                    throw new IllegalArgumentException("headPerspective.clipHull points require three coordinates");
                for (float component : point) if (!Float.isFinite(component))
                    throw new IllegalArgumentException("headPerspective.clipHull must be finite");
            }
        }
    }

    public static final class Style {
        public RampSurface[] surfaces;
        public String type = "default";
        public String normalTexture = "";
        public String normalEncoding = "rgb";
        public float normalStrength = 0.35f;
        public float normalGreenSign = 1.0f;
        public float sphereStrength = 1.0f;
        public float toonStrength = 1.0f;
        public float depthBias = 0.0f;
        public Boolean doubleSided;
        public float opacity = 1.0f;
        public float bangsOpacity = 1.0f;
        public float eyeShadeStrength = 0.0f;
        public float bangsReveal = 0.0f;
        public int celLevels = 0;
        public float celThreshold = 0.3f;
        public float celSoftness = 0.0f;
        public float[] shadowColor;
        public float[] baseColorTint = {1, 1, 1};
        public float baseColorContrast = 1;
        public float faceNormalFlatten = 0.0f;
        public float faceTextureSoftening = 0.0f;
        public float[] faceSkinColor = {0.95f, 0.83f, 0.79f};
        public float[] faceShadowColor;
        public Float rimStrength;
        public float rimWidthPixels = 2.0f;
        public float rimDepthThreshold = 0.02f;
        public Float shadowStrength;
        public Float outlineScale;
        public float[] outlineColor;
        public Boolean outlineEnabled;
        public float outlineTextureMix = 0;
        public Float specularStrength;
        public float hairSpecularShift = 0.15f;
        public float hairSpecularPower = 96;
        public float headPerspectiveWeight = 1;

        public int kind() {
            return switch (type) {
                case "default", "fabric" -> 0;
                case "face" -> 1;
                case "skin" -> 2;
                case "hair" -> 3;
                case "metal" -> 4;
                case "eye", "unlit" -> 5;
                default -> throw new IllegalArgumentException("Unknown material type: " + type);
            };
        }

        public int normalEncodingId() {
            return switch (normalEncoding) {
                case "rgb" -> 0;
                case "rg" -> 1;
                default -> throw new IllegalArgumentException("Unknown normal encoding: " + normalEncoding);
            };
        }

        public float shadow() {
            return bounded(shadowStrength, switch (kind()) { case 1 -> 0.28f; case 2 -> 0.42f; case 5 -> 0.1f; default -> 0.8f; }, 0, 1);
        }
        public float opacity() { return bounded(opacity, 1, 0, 1); }
        public float bangsOpacity() { return bounded(bangsOpacity, 1, 0.25f, 1); }
        public float rim() {
            return bounded(rimStrength, switch (kind()) { case 1, 5 -> 0; case 2 -> 0.3f; default -> 1; }, 0, 2);
        }
        public float outline() {
            return bounded(outlineScale, switch (kind()) { case 1 -> 0.45f; case 2 -> 0.65f; case 5 -> 0; default -> 0.8f; }, 0, 3);
        }
        public float specular() {
            return bounded(specularStrength, switch (kind()) { case 1, 2, 5 -> 0; case 3 -> 0.12f; case 4 -> 0.45f; default -> 0.025f; }, 0, 2);
        }
        public static float[] color(float[] value, String field) {
            return color(value, field, 1);
        }
        public static float[] color(float[] value, String field, float maximum) {
            if (value == null || value.length != 3)
                throw new IllegalArgumentException(field + " must contain exactly three RGB values");
            for (float component : value) {
                if (!Float.isFinite(component) || component < 0 || component > maximum)
                    throw new IllegalArgumentException(field + " components must be between 0 and " + maximum);
            }
            return value;
        }
        public static float bounded(Float value, float defaultValue, float min, float max) {
            if (value == null) return defaultValue;
            if (!Float.isFinite(value)) throw new IllegalArgumentException("Material values must be finite");
            return Math.max(min, Math.min(max, value));
        }
    }
}
