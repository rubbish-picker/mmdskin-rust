package com.shiroha.mmdskin.render.pipeline;

import com.shiroha.mmdskin.bridge.runtime.NativeScenePort;
import com.shiroha.mmdskin.config.ModelConfigData;
import com.shiroha.mmdskin.config.ModelConfigManager;
import net.minecraft.client.Minecraft;
import net.minecraft.util.Mth;
import net.minecraft.world.entity.LivingEntity;

/** 文件职责：计算并同步模型眼球追踪姿态。 */
public final class EyeTrackingHelper {

    private static final float MAX_EYE_ANGLE = 0.1745f;

    private static final float MIN_HORIZONTAL_DIST = 0.01f;

    private EyeTrackingHelper() {
    }

    public static void updateEyeTracking(NativeScenePort scenePort,
                                         long modelHandle,
                                         LivingEntity entity,
                                         float entityYaw,
                                         float tickDelta,
                                         String modelName) {
        ModelConfigData modelConfig = ModelConfigManager.getConfig(modelName);
        if (!modelConfig.eyeTrackingEnabled) {
            scenePort.setEyeTrackingEnabled(modelHandle, false);
            return;
        }

        updateEyeTrackingInternal(scenePort, modelHandle, entity, entityYaw, tickDelta, modelConfig.eyeMaxAngle);
    }

    public static void updateEyeTracking(NativeScenePort scenePort,
                                         long modelHandle,
                                         LivingEntity entity,
                                         float entityYaw,
                                         float tickDelta) {
        updateEyeTrackingInternal(scenePort, modelHandle, entity, entityYaw, tickDelta, MAX_EYE_ANGLE);
    }

    private static void updateEyeTrackingInternal(NativeScenePort scenePort,
                                                  long modelHandle,
                                                  LivingEntity entity,
                                                  float entityYaw,
                                                  float tickDelta,
                                                  float maxAngle) {
        Minecraft mc = Minecraft.getInstance();
        if (mc.player == null || mc.gameRenderer == null) {
            return;
        }

        double camX = mc.gameRenderer.getMainCamera().getPosition().x;
        double camY = mc.gameRenderer.getMainCamera().getPosition().y;
        double camZ = mc.gameRenderer.getMainCamera().getPosition().z;

        double eyeX = Mth.lerp(tickDelta, entity.xo, entity.getX());
        double eyeY = Mth.lerp(tickDelta, entity.yo, entity.getY()) + entity.getEyeHeight();
        double eyeZ = Mth.lerp(tickDelta, entity.zo, entity.getZ());

        var angles = EyeTrackingAngles.calculate(camX - eyeX, camY - eyeY, camZ - eyeZ,
            entityYaw, Mth.rotLerp(tickDelta, entity.yHeadRotO, entity.yHeadRot),
            entity.getXRot(), maxAngle);

        scenePort.setEyeTrackingEnabled(modelHandle, true);
        scenePort.setEyeMaxAngle(modelHandle, maxAngle);
        scenePort.setEyeAngle(modelHandle, angles.pitch(), angles.yaw());
    }

    public static void disableEyeTracking(NativeScenePort scenePort, long modelHandle) {
        scenePort.setEyeTrackingEnabled(modelHandle, false);
    }
}
