package com.shiroha.mmdskin.player.animation;

/** Per-player air phases, advanced once per game tick rather than per render. */
public final class AirborneAnimation {
    public enum Phase { GROUND, RISING, FALLING, LANDING }

    private Phase phase = Phase.GROUND;
    private int lastTick = Integer.MIN_VALUE;
    private int airTicks;
    private int landedAt;

    public Phase update(int tick, boolean grounded, double verticalVelocity, boolean suspended) {
        if (suspended || !Double.isFinite(verticalVelocity)) {
            reset();
            lastTick = tick;
            return phase;
        }
        if (lastTick == tick) return phase;
        if (lastTick != Integer.MIN_VALUE && (tick < lastTick || tick - lastTick > 2)) reset();
        lastTick = tick;
        if (!grounded) {
            airTicks++;
            if (verticalVelocity > 0.03) phase = Phase.RISING;
            else if (airTicks >= 2 || phase == Phase.RISING || phase == Phase.FALLING) phase = Phase.FALLING;
            else phase = Phase.GROUND;
        } else {
            if (phase == Phase.RISING || phase == Phase.FALLING) {
                phase = Phase.LANDING;
                landedAt = tick;
            } else if (phase == Phase.LANDING && tick - landedAt >= 4) {
                phase = Phase.GROUND;
            }
            airTicks = 0;
        }
        return phase;
    }

    public void reset() {
        phase = Phase.GROUND;
        lastTick = Integer.MIN_VALUE;
        airTicks = 0;
    }
}
