package com.shiroha.mmdskin.preview;

import com.google.gson.Gson;
import com.mojang.blaze3d.systems.RenderSystem;
import com.shiroha.mmdskin.NativeFunc;
import com.shiroha.mmdskin.bridge.runtime.NativeRenderBackendPort;
import com.shiroha.mmdskin.config.ConfigData;
import com.shiroha.mmdskin.render.material.ModelMaterial;
import com.shiroha.mmdskin.render.material.toon.*;
import com.shiroha.mmdskin.render.shader.ToonShaderCpu;
import org.joml.Matrix4f;
import org.lwjgl.glfw.GLFW;
import org.lwjgl.glfw.GLFWErrorCallback;
import org.lwjgl.opengl.GL;
import org.lwjgl.opengl.GL33C;
import org.lwjgl.system.MemoryUtil;

import javax.imageio.ImageIO;
import java.awt.image.BufferedImage;
import java.lang.reflect.Proxy;
import java.nio.ByteBuffer;
import java.nio.FloatBuffer;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.Map;

/** Standalone inspection of the production JNI simulation, shaders and material passes. */
public final class ModelPreview {
    private final NativeFunc engine = new NativeFunc();
    private final Map<String, Integer> textures = new HashMap<>();
    private final Gson gson = new Gson();
    private final ToonShaderCpu shader = new ToonShaderCpu();
    private final PreviewMultisampleTarget antialias = new PreviewMultisampleTarget();
    private long model, animation, window;
    private int vao, positions, normals, uvs, indices, indexSize, indexType, meshCount;
    private int outputFramebuffer, outputColor, outputDepth;
    private ByteBuffer positionData, normalData, uvData, meshes, morphs;
    private ModelMaterial[] materials;
    private ConfigData config;
    private Path directory, output;
    private int width, height;
    private float yaw;
    private boolean aa;
    private String framing;
    private Path profileFile;
    private boolean fixedPanelPose;
    private Matrix4f packageView, packageProjection;

    public static void main(String[] args) throws Exception {
        var options = new HashMap<String, String>();
        for (int i = 0; i < args.length; i += 2) options.put(args[i], args[i + 1]);
        new ModelPreview().run(options);
    }

    private void run(Map<String, String> options) throws Exception {
        long start = System.nanoTime();
        Path modelFile = Path.of(options.get("--model")).toAbsolutePath();
        directory = modelFile.getParent();
        output = Path.of(options.getOrDefault("--output", "build/preview/model.png")).toAbsolutePath();
        framing = options.getOrDefault("--framing", "reference");
        profileFile = options.containsKey("--profile") ? Path.of(options.get("--profile")) : null;
        width = Integer.parseInt(options.getOrDefault("--width", framing.equals("reference") ? "2560" : "1000"));
        height = Integer.parseInt(options.getOrDefault("--height", framing.equals("reference") ? "1600" : "1400"));
        if (options.containsKey("--cameras")) {
            var cameras = com.google.gson.JsonParser.parseString(Files.readString(Path.of(options.get("--cameras"))));
            var view = cameras.getAsJsonObject().getAsJsonObject("accepted").getAsJsonObject("views")
                    .getAsJsonObject(options.getOrDefault("--view", "front"));
            width = view.getAsJsonArray("native_px").get(0).getAsInt();
            height = view.getAsJsonArray("native_px").get(1).getAsInt();
            packageView = matrix(view.getAsJsonArray("world_to_camera_rows")).rotateX((float)(Math.PI / 2)).scale(.08f);
            packageProjection = matrix(view.getAsJsonArray("projection_rows"));
        }
        yaw = Float.parseFloat(options.getOrDefault("--yaw", "0"));
        aa = Boolean.parseBoolean(options.getOrDefault("--aa", "true"));
        boolean live = Boolean.parseBoolean(options.getOrDefault("--live", "false"));
        config = options.containsKey("--config")
                ? gson.fromJson(Files.readString(Path.of(options.get("--config"))), ConfigData.class) : new ConfigData();
        System.load(Path.of(options.getOrDefault("--native", "rust_engine/target/release/mmd_engine.dll")).toAbsolutePath().toString());
        GLFWErrorCallback.createPrint(System.err).set();
        if (!GLFW.glfwInit()) throw new IllegalStateException("Cannot initialize GLFW");
        GLFW.glfwWindowHint(GLFW.GLFW_CONTEXT_VERSION_MAJOR, 3);
        GLFW.glfwWindowHint(GLFW.GLFW_CONTEXT_VERSION_MINOR, 3);
        GLFW.glfwWindowHint(GLFW.GLFW_OPENGL_PROFILE, GLFW.GLFW_OPENGL_CORE_PROFILE);
        GLFW.glfwWindowHint(GLFW.GLFW_VISIBLE, live ? GLFW.GLFW_TRUE : GLFW.GLFW_FALSE);
        window = GLFW.glfwCreateWindow(live ? Math.min(width, 1600) : 64,
                live ? Math.min(height, 1000) : 64, "MMD Material Preview", 0, 0);
        if (window == 0) throw new IllegalStateException("Cannot create preview context");
        GLFW.glfwMakeContextCurrent(window);
        GL.createCapabilities();
        outputFramebuffer = GL33C.glGenFramebuffers();
        outputColor = GL33C.glGenRenderbuffers(); outputDepth = GL33C.glGenRenderbuffers();
        GL33C.glBindFramebuffer(GL33C.GL_FRAMEBUFFER, outputFramebuffer);
        GL33C.glBindRenderbuffer(GL33C.GL_RENDERBUFFER, outputColor);
        GL33C.glRenderbufferStorage(GL33C.GL_RENDERBUFFER, GL33C.GL_RGBA8, width, height);
        GL33C.glFramebufferRenderbuffer(GL33C.GL_FRAMEBUFFER, GL33C.GL_COLOR_ATTACHMENT0,
                GL33C.GL_RENDERBUFFER, outputColor);
        GL33C.glBindRenderbuffer(GL33C.GL_RENDERBUFFER, outputDepth);
        GL33C.glRenderbufferStorage(GL33C.GL_RENDERBUFFER, GL33C.GL_DEPTH_COMPONENT24, width, height);
        GL33C.glFramebufferRenderbuffer(GL33C.GL_FRAMEBUFFER, GL33C.GL_DEPTH_ATTACHMENT,
                GL33C.GL_RENDERBUFFER, outputDepth);
        if (GL33C.glCheckFramebufferStatus(GL33C.GL_FRAMEBUFFER) != GL33C.GL_FRAMEBUFFER_COMPLETE)
            throw new IllegalStateException("Incomplete preview output framebuffer");
        RenderSystem.initRenderThread();
        engine.SetPhysicsConfig(config.physicsEnabled, config.physicsGravityY, config.physicsFps,
                config.physicsMaxSubstepCount, config.physicsInertiaStrength, config.physicsMaxLinearVelocity,
                config.physicsMaxAngularVelocity, config.physicsJointsEnabled, config.physicsKinematicFilter, false);
        model = engine.LoadModelPMX(modelFile.toString(), directory.toString(), 3);
        if (model == 0) throw new IllegalStateException("Cannot load " + modelFile);
        engine.SetPhysicsEnabled(model, Boolean.parseBoolean(options.getOrDefault("--physics", "true")));
        Files.createDirectories(output.getParent());
        String[] morphNames = new String[(int) engine.GetMorphCount(model)];
        for (int i = 0; i < morphNames.length; i++) morphNames[i] = engine.GetMorphName(model, i);
        Files.writeString(output.resolveSibling("morph-names.json"), gson.toJson(morphNames));
        Files.writeString(output.resolveSibling("bone-names.json"), engine.GetBoneNames(model));
        if (options.containsKey("--animation")) {
            Path selected = Path.of(options.get("--animation"));
            Path panel = directory.resolve("anims/character-panel.vmd");
            fixedPanelPose = Files.isRegularFile(panel) && Files.mismatch(selected, panel) == -1;
            animation = engine.LoadAnimation(model, Path.of(options.get("--animation")).toAbsolutePath().toString());
            if (animation == 0) throw new IllegalStateException("Cannot load animation");
            engine.ChangeModelAnim(model, animation, 0);
            engine.SetLayerLoop(model, 0, true);
        }
        initializeMaterials(); initializeGeometry();
        if (!shader.init()) throw new IllegalStateException("Production shader compilation failed");
        int frames = Integer.parseInt(options.getOrDefault("--frames", "180"));
        int captureEvery = Integer.parseInt(options.getOrDefault("--capture-every", "0"));
        float dt = 1f / 120f;
        for (int frame = 1; frame <= frames; frame++) {
            engine.UpdateModel(model, dt);
            if (captureEvery > 0 && frame % captureEvery == 0) {
                render();
                capture(output.resolveSibling(output.getFileName() + ".frames")
                        .resolve(String.format("%05d.png", frame)));
            }
        }
        render(); capture();
        var activeMorphs = new java.util.LinkedHashMap<String, Float>();
        for (int i = 0; i < morphNames.length; i++) {
            float weight = engine.GetMorphWeight(model, i);
            if (weight != 0) activeMorphs.put(morphNames[i], weight);
        }
        Files.writeString(output.resolveSibling(output.getFileName() + ".morphs.json"), gson.toJson(activeMorphs));
        String[] boneNames = gson.fromJson(engine.GetBoneNames(model), String[].class);
        ByteBuffer bones = MemoryUtil.memAlloc(boneNames.length * 12);
        try {
            engine.CopyBonePositionsToBuffer(model, bones);
            var bonePositions = new java.util.LinkedHashMap<String, float[]>();
            for (int i = 0; i < boneNames.length; i++) bonePositions.put(boneNames[i],
                    new float[]{bones.getFloat(i * 12), bones.getFloat(i * 12 + 4), bones.getFloat(i * 12 + 8)});
            Files.writeString(output.resolveSibling(output.getFileName() + ".bones.json"), gson.toJson(bonePositions));
        } finally { MemoryUtil.memFree(bones); }
        Files.writeString(output.resolveSibling("model-physics.json"), engine.GetPhysicsDebugInfo(model));
        System.out.printf("Rendered %s in %.3fs; output=%s%n", modelFile.getFileName(),
                (System.nanoTime() - start) / 1e9, output);
        while (live && !GLFW.glfwWindowShouldClose(window)) {
            GLFW.glfwPollEvents();
            engine.UpdateModel(model, dt);
            render();
            try (var stack = org.lwjgl.system.MemoryStack.stackPush()) {
                var w = stack.mallocInt(1); var h = stack.mallocInt(1);
                GLFW.glfwGetFramebufferSize(window, w, h);
                GL33C.glBindFramebuffer(GL33C.GL_READ_FRAMEBUFFER, outputFramebuffer);
                GL33C.glBindFramebuffer(GL33C.GL_DRAW_FRAMEBUFFER, 0);
                GL33C.glBlitFramebuffer(0, 0, width, height, 0, 0, w.get(0), h.get(0),
                        GL33C.GL_COLOR_BUFFER_BIT, GL33C.GL_LINEAR);
            }
            GLFW.glfwSwapBuffers(window);
            if (GLFW.glfwGetKey(window, GLFW.GLFW_KEY_ESCAPE) == GLFW.GLFW_PRESS) break;
            if (GLFW.glfwGetKey(window, GLFW.GLFW_KEY_LEFT) == GLFW.GLFW_PRESS) yaw -= 1;
            if (GLFW.glfwGetKey(window, GLFW.GLFW_KEY_RIGHT) == GLFW.GLFW_PRESS) yaw += 1;
            Thread.sleep(8);
        }
        shader.cleanup(); antialias.dispose();
        if (animation != 0) engine.DeleteAnimation(animation);
        engine.DeleteModel(model);
        for (int texture : textures.values()) GL33C.glDeleteTextures(texture);
        for (int buffer : new int[]{positions, normals, uvs, indices}) GL33C.glDeleteBuffers(buffer);
        for (ByteBuffer buffer : new ByteBuffer[]{positionData, normalData, uvData, meshes, morphs}) MemoryUtil.memFree(buffer);
        GL33C.glDeleteVertexArrays(vao);
        GL33C.glDeleteFramebuffers(outputFramebuffer);
        GL33C.glDeleteRenderbuffers(outputColor); GL33C.glDeleteRenderbuffers(outputDepth);
        GLFW.glfwDestroyWindow(window); GLFW.glfwTerminate();
    }

    private void initializeMaterials() throws Exception {
        var profile = profileFile == null ? ToonMaterialProfile.load(directory)
                : gson.fromJson(Files.readString(profileFile), ToonMaterialProfile.class);
        NativeRenderBackendPort port = (NativeRenderBackendPort) Proxy.newProxyInstance(
                ModelPreview.class.getClassLoader(), new Class[]{NativeRenderBackendPort.class}, (proxy, method, args) ->
                    switch (method.getName()) {
                        case "getBoneNames" -> engine.GetBoneNames((long) args[0]);
                        case "getBoneCount" -> engine.GetBoneCount((long) args[0]);
                        case "getVertexCount" -> engine.GetVertexCount((long) args[0]);
                        case "copyBonePositionsToBuffer" -> engine.CopyBonePositionsToBuffer((long) args[0], (ByteBuffer) args[1]);
                        case "copySkinningMatricesToBuffer" -> engine.CopySkinningMatricesToBuffer((long) args[0], (ByteBuffer) args[1]);
                        default -> throw new UnsupportedOperationException(method.getName());
                    });
        var head = profile.headBone.isBlank() ? null : new ToonHeadPose(port, model, profile.headBone);
        var headPerspective = ToonHeadPerspective.create(port, model, profile.headPerspective);
        if (headPerspective != null)
            headPerspective.eligibilityTexture(texture(ToonMaterialProfile.resolveTexture(directory,
                    profile.headPerspective.eligibilityTexture).toString()));
        materials = new ModelMaterial[(int) engine.GetMaterialCount(model)];
        for (int i = 0; i < materials.length; i++) {
            var material = materials[i] = new ModelMaterial();
            material.name = engine.GetMaterialName(model, i);
            material.texturePath = engine.GetMaterialTex(model, i);
            material.tex = texture(material.texturePath);
            var data = gson.fromJson(engine.GetMaterialRenderInfo(model, i), ToonMaterialData.class);
            data.style = profile.resolve(material.name, i); data.headPose = head;
            data.headPerspective = headPerspective;
            RampSurface.load(data.style, directory, this::texture);
            data.sphereTexture = texture(engine.GetMaterialSpTex(model, i));
            data.toonTexture = texture(engine.GetMaterialToonTex(model, i));
            if (!data.style.normalTexture.isBlank())
                data.normalTexture = texture(ToonMaterialProfile.resolveTexture(directory, data.style.normalTexture).toString());
            material.toon = data;
        }
    }

    private int texture(String filename) {
        if (filename == null || filename.isBlank()) return 0;
        return textures.computeIfAbsent(filename, file -> {
            long decoded = engine.LoadTexture(file);
            if (decoded == 0) throw new IllegalStateException("Cannot load texture " + file);
            try {
                int w = engine.GetTextureX(decoded), h = engine.GetTextureY(decoded);
                boolean hasAlpha = engine.TextureHasAlpha(decoded);
                ByteBuffer pixels = MemoryUtil.memAlloc(w * h * (hasAlpha ? 4 : 3));
                try {
                    engine.CopyDataToByteBuffer(pixels, engine.GetTextureData(decoded), pixels.capacity());
                    int texture = GL33C.glGenTextures();
                    GL33C.glBindTexture(GL33C.GL_TEXTURE_2D, texture);
                    GL33C.glPixelStorei(GL33C.GL_UNPACK_ALIGNMENT, 1);
                    GL33C.glTexImage2D(GL33C.GL_TEXTURE_2D, 0, GL33C.GL_RGBA8, w, h, 0,
                            hasAlpha ? GL33C.GL_RGBA : GL33C.GL_RGB, GL33C.GL_UNSIGNED_BYTE, pixels);
                    GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_MAX_LEVEL, 31 - Integer.numberOfLeadingZeros(Math.max(w, h)));
                    GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_MIN_FILTER, GL33C.GL_LINEAR_MIPMAP_LINEAR);
                    GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_MAG_FILTER, GL33C.GL_LINEAR);
                    GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_WRAP_S, GL33C.GL_CLAMP_TO_EDGE);
                    GL33C.glTexParameteri(GL33C.GL_TEXTURE_2D, GL33C.GL_TEXTURE_WRAP_T, GL33C.GL_CLAMP_TO_EDGE);
                    GL33C.glGenerateMipmap(GL33C.GL_TEXTURE_2D);
                    return texture;
                } finally { MemoryUtil.memFree(pixels); }
            } finally { engine.DeleteTexture(decoded); }
        });
    }

    private void initializeGeometry() {
        int vertices = (int) engine.GetVertexCount(model);
        positionData = MemoryUtil.memAlloc(vertices * 12); normalData = MemoryUtil.memAlloc(vertices * 12);
        uvData = MemoryUtil.memAlloc(vertices * 8);
        meshCount = (int) engine.GetSubMeshCount(model); meshes = MemoryUtil.memAlloc(meshCount * 20);
        morphs = MemoryUtil.memAlloc(engine.GetMaterialMorphResultCount(model) * 224);
        indexSize = (int) engine.GetIndexElementSize(model);
        indexType = switch (indexSize) { case 1 -> GL33C.GL_UNSIGNED_BYTE; case 2 -> GL33C.GL_UNSIGNED_SHORT; default -> GL33C.GL_UNSIGNED_INT; };
        vao = GL33C.glGenVertexArrays(); GL33C.glBindVertexArray(vao);
        positions = GL33C.glGenBuffers(); normals = GL33C.glGenBuffers(); uvs = GL33C.glGenBuffers();
        indices = GL33C.glGenBuffers();
        ByteBuffer data = MemoryUtil.memAlloc((int) engine.GetIndexCount(model) * indexSize);
        engine.CopyDataToByteBuffer(data, engine.GetIndices(model), data.capacity());
        GL33C.glBindBuffer(GL33C.GL_ELEMENT_ARRAY_BUFFER, indices);
        GL33C.glBufferData(GL33C.GL_ELEMENT_ARRAY_BUFFER, data, GL33C.GL_STATIC_DRAW);
        MemoryUtil.memFree(data);
    }

    private void upload(int buffer, int attribute, int size, ByteBuffer data, long address) {
        data.clear(); engine.CopyDataToByteBuffer(data, address, data.capacity());
        GL33C.glBindBuffer(GL33C.GL_ARRAY_BUFFER, buffer);
        GL33C.glBufferData(GL33C.GL_ARRAY_BUFFER, data, GL33C.GL_DYNAMIC_DRAW);
        GL33C.glEnableVertexAttribArray(attribute);
        GL33C.glVertexAttribPointer(attribute, size, GL33C.GL_FLOAT, false, 0, 0);
    }

    private static Matrix4f matrix(com.google.gson.JsonArray rows) {
        float[] elements = new float[16];
        for (int row = 0; row < 4; row++)
            for (int col = 0; col < 4; col++)
                elements[4 * col + row] = rows.get(row).getAsJsonArray().get(col).getAsFloat();
        return new Matrix4f().set(elements);
    }

    private void render() {
        GL33C.glBindFramebuffer(GL33C.GL_FRAMEBUFFER, outputFramebuffer);
        GL33C.glViewport(0, 0, width, height);
        GL33C.glClearColor(.09f, .22f, .38f, 1);
        if (packageView != null) GL33C.glClearColor(30f/255,43f/255,59f/255,1);
        GL33C.glClear(GL33C.GL_COLOR_BUFFER_BIT | GL33C.GL_DEPTH_BUFFER_BIT);
        GL33C.glBindVertexArray(vao); GL33C.glBindBuffer(GL33C.GL_ELEMENT_ARRAY_BUFFER, indices);
        upload(positions, 0, 3, positionData, engine.GetPoss(model));
        upload(normals, 1, 3, normalData, engine.GetNormals(model));
        upload(uvs, 2, 2, uvData, engine.GetUVs(model));
        engine.BatchGetSubMeshData(model, meshes); engine.CopyMaterialMorphResultsToBuffer(model, morphs);
        float halfHeight = framing.equals("reference") ? 14.73f : 11;
        var projection = new Matrix4f().ortho(-width / (float) height * halfHeight, width / (float) height * halfHeight,
                -halfHeight, halfHeight, .1f, 100);
        var modelView = new Matrix4f().translation(framing.equals("reference") ? .37f : 0,
                framing.equals("reference") ? -11.31f : -10, -40).rotateY((float) Math.toRadians(yaw));
        FloatBuffer projectionData = MemoryUtil.memAllocFloat(16), modelViewData = MemoryUtil.memAllocFloat(16);
        (packageProjection == null ? projection : packageProjection).get(projectionData);
        (packageView == null ? modelView : packageView).get(modelViewData);
        PreviewMultisampleTarget.Scope target = aa ? antialias.begin() : null;
        try {
            GL33C.glEnable(GL33C.GL_DEPTH_TEST); GL33C.glDepthFunc(GL33C.GL_LEQUAL);
            RenderSystem.depthMask(true); RenderSystem.enableBlend();
            RenderSystem.blendFunc(GL33C.GL_SRC_ALPHA, GL33C.GL_ONE_MINUS_SRC_ALPHA);
            GL33C.glCullFace(GL33C.GL_BACK);
            shader.useMain(); shader.setProjectionMatrix(projectionData); shader.setModelViewMatrix(modelViewData);
            shader.setSampler0(0); shader.setLightIntensity(1); shader.setToonLevels(config.toonLevels);
            shader.setLightDirection(-.5f, 1.25f, 1); shader.setAlphaCutoff(.1f);
            shader.setShadowColor(config.toonShadowR, config.toonShadowG, config.toonShadowB);
            shader.setRimLight(config.toonRimPower, config.toonRimIntensity);
            shader.setSpecular(config.toonSpecularPower, config.toonSpecularIntensity);
            ToonMaterialRenderer.draw(shader, materials, meshes, morphs, meshCount, indexSize, indexType,
                    (id, alpha) -> alpha, false, false);
            if (config.toonOutlineEnabled) {
                shader.useOutline(); shader.setOutlineProjectionMatrix(projectionData); shader.setOutlineModelViewMatrix(modelViewData);
                shader.setOutlineSampler0(0); shader.setOutlineAlphaCutoff(.1f); shader.setOutlineWidth(config.toonOutlineWidth);
                shader.setOutlineColor(config.toonOutlineR, config.toonOutlineG, config.toonOutlineB);
                GL33C.glCullFace(GL33C.GL_FRONT); RenderSystem.enableCull(); RenderSystem.depthMask(false);
                ToonMaterialRenderer.draw(shader, materials, meshes, morphs, meshCount, indexSize, indexType,
                        (id, alpha) -> alpha, true, packageView != null && fixedPanelPose);
                RenderSystem.depthMask(true); GL33C.glCullFace(GL33C.GL_BACK);
            }
        } finally {
            if (target != null) target.close();
            MemoryUtil.memFree(projectionData); MemoryUtil.memFree(modelViewData);
        }
        int error = GL33C.glGetError();
        if (error != GL33C.GL_NO_ERROR) throw new IllegalStateException("Preview OpenGL error: 0x" + Integer.toHexString(error));
    }

    private void capture() throws Exception {
        capture(output);
    }

    private void capture(Path destination) throws Exception {
        ByteBuffer pixels = MemoryUtil.memAlloc(width * height * 4);
        try {
            GL33C.glReadPixels(0, 0, width, height, GL33C.GL_RGBA, GL33C.GL_UNSIGNED_BYTE, pixels);
            var image = new BufferedImage(width, height, BufferedImage.TYPE_INT_ARGB);
            for (int y = 0; y < height; y++) for (int x = 0; x < width; x++) {
                int i = ((height - y - 1) * width + x) * 4;
                image.setRGB(x, y, 0xff000000 | (pixels.get(i) & 255) << 16 | (pixels.get(i + 1) & 255) << 8 | pixels.get(i + 2) & 255);
            }
            Files.createDirectories(destination.getParent()); ImageIO.write(image, "png", destination.toFile());
        } finally { MemoryUtil.memFree(pixels); }
    }
}
