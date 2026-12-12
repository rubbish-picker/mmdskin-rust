package com.shiroha.mmdskin.renderer.runtime.model.helper;

import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class EyeTrackingAnglesTest {
    @Test void cameraAlignedWithTurnedAndPitchedHeadKeepsEyesNeutral() {
        double pitch = Math.toRadians(25);
        var angles = EyeTrackingAngles.calculate(-3 * Math.cos(pitch), -3 * Math.sin(pitch), 0,
            30, 90, 25, .1745f);
        assertEquals(0, angles.pitch(), 1e-6);
        assertEquals(0, angles.yaw(), 1e-6);
    }

    @Test void gazeUsesTheSameHeadTurnLimitAsRendering() {
        double yaw = Math.toRadians(80);
        var angles = EyeTrackingAngles.calculate(-3 * Math.sin(yaw), 0, 3 * Math.cos(yaw),
            0, 130, 0, .1745f);
        assertEquals(0, angles.yaw(), 1e-6);
    }

    @Test void behindAndVeryNearCamerasDoNotForceEyesToTheirLimits() {
        assertEquals(new EyeTrackingAngles.Angles(0, 0),
            EyeTrackingAngles.calculate(1, 0, -1, 0, 0, 0, .1745f));
        assertEquals(new EyeTrackingAngles.Angles(0, 0),
            EyeTrackingAngles.calculate(.05, .01, .05, 0, 0, 0, .1745f));
        var near = EyeTrackingAngles.calculate(.3, 0, .3, 0, 0, 0, .1745f);
        var far = EyeTrackingAngles.calculate(3, 0, 3, 0, 0, 0, .1745f);
        assertTrue(near.yaw() > 0 && near.yaw() < far.yaw());
        assertEquals(.1745f, far.yaw(), 1e-6);
    }

    @Test void wrappingAcross180DegreesKeepsGazeContinuous() {
        var before = EyeTrackingAngles.calculate(0, 0, -3, 179, 181, 0, .1745f);
        var after = EyeTrackingAngles.calculate(0, 0, -3, -181, -179, 0, .1745f);
        assertEquals(before.yaw(), after.yaw(), 1e-6);
    }
}
