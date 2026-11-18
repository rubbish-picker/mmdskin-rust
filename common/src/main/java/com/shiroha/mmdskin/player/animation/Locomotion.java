package com.shiroha.mmdskin.player.animation;

/** Distinguishes motion from network jitter; it does not change clip cadence. */
public final class Locomotion {
    private Locomotion() {}

    public static boolean isMoving(double dx, double dz) {
        return Double.isFinite(dx) && Double.isFinite(dz) && dx * dx + dz * dz > 0.000004;
    }

}
