package com.shiroha.mmdskin.renderer.runtime.model.helper;

import com.shiroha.mmdskin.NativeFunc;
import com.shiroha.mmdskin.config.ModelConfigData;
import com.shiroha.mmdskin.config.ModelConfigManager;
import net.minecraft.client.Minecraft;
import net.minecraft.util.Mth;
import net.minecraft.world.entity.LivingEntity;

/**
 * 眼球追踪工具类。
 */
public final class EyeTrackingHelper {

    private static final float MAX_EYE_ANGLE = 0.1745f;

    private EyeTrackingHelper() {

    }

    public static void updateEyeTracking(NativeFunc nf, long modelHandle,
            LivingEntity entity, float entityYaw, float tickDelta, String modelName) {

        ModelConfigData modelConfig = ModelConfigManager.getLiveConfig(modelName);

        if (!modelConfig.eyeTrackingEnabled) {
            nf.SetEyeTrackingEnabled(modelHandle, false);
            return;
        }

        float maxAngle = modelConfig.eyeMaxAngle;
        updateEyeTrackingInternal(nf, modelHandle, entity, entityYaw, tickDelta, maxAngle);
    }

    public static void updateEyeTracking(NativeFunc nf, long modelHandle,
            LivingEntity entity, float entityYaw, float tickDelta) {
        updateEyeTrackingInternal(nf, modelHandle, entity, entityYaw, tickDelta, MAX_EYE_ANGLE);
    }

    private static void updateEyeTrackingInternal(NativeFunc nf, long modelHandle,
            LivingEntity entity, float entityYaw, float tickDelta, float maxAngle) {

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

        nf.SetEyeTrackingEnabled(modelHandle, true);
        nf.SetEyeMaxAngle(modelHandle, maxAngle);
        nf.SetEyeAngle(modelHandle, angles.pitch(), angles.yaw());
    }

    public static void disableEyeTracking(NativeFunc nf, long modelHandle) {
        nf.SetEyeTrackingEnabled(modelHandle, false);
    }
}
