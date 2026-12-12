package com.shiroha.mmdskin.player.animation;

import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class LocomotionTest {
    @Test void stoppedPlayerAndNetworkNoiseDoNotWalkInPlace() {
        assertFalse(Locomotion.isMoving(0, 0));
        assertFalse(Locomotion.isMoving(0.0001, -0.0001));
        assertFalse(Locomotion.isMoving(Double.NaN, 0));
        assertFalse(Locomotion.isMoving(Double.POSITIVE_INFINITY, 0));
    }
    @Test void walkingDetectionHandlesSlowFastAndDiagonalMovement() {
        assertTrue(Locomotion.isMoving(0, 0.01));
        assertTrue(Locomotion.isMoving(-1, 0));
        assertTrue(Locomotion.isMoving(.1, -.1));
    }
}
