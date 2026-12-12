package com.shiroha.mmdskin.renderer.runtime.model.helper;

/** Camera direction in the rendered head's local frame, in radians. */
final class EyeTrackingAngles {
    record Angles(float pitch, float yaw) {}

    private EyeTrackingAngles() {}

    static Angles calculate(double dx, double dy, double dz, float bodyYaw,
                            float headYaw, float headPitch, float maxAngle) {
        double headOffset = Math.IEEEremainder(headYaw - bodyYaw, 360.0);
        double yaw = Math.toRadians(bodyYaw + clamp(headOffset, -80, 80));
        double pitch = Math.toRadians(clamp(headPitch, -50, 50));
        double x = dx * Math.cos(yaw) + dz * Math.sin(yaw);
        double z = -dx * Math.sin(yaw) + dz * Math.cos(yaw);
        double y = dy * Math.cos(pitch) + z * Math.sin(pitch);
        z = -dy * Math.sin(pitch) + z * Math.cos(pitch);
        double distance = Math.sqrt(dx * dx + dy * dy + dz * dz);
        if (z <= 0 || distance <= 0.15) return new Angles(0, 0);
        double fade = clamp((distance - 0.15) / 0.6, 0, 1);
        fade = fade * fade * (3 - 2 * fade);
        return new Angles(
            (float) (clamp(Math.atan2(-y, Math.hypot(x, z)), -maxAngle, maxAngle) * fade),
            (float) (clamp(Math.atan2(x, z), -maxAngle, maxAngle) * fade));
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
