package com.shiroha.mmdskin.player.animation;

import org.junit.jupiter.api.Test;
import static com.shiroha.mmdskin.player.animation.AirborneAnimation.Phase.*;
import static org.junit.jupiter.api.Assertions.*;

class AirborneAnimationTest {
    @Test void jumpApexAndLandingFollowActualContact() {
        var a = new AirborneAnimation();
        assertEquals(GROUND, a.update(0, true, 0, false));
        assertEquals(RISING, a.update(1, false, .42, false));
        assertEquals(RISING, a.update(2, false, .2, false));
        assertEquals(FALLING, a.update(3, false, -.01, false));
        assertEquals(FALLING, a.update(4, false, -.2, false));
        assertEquals(LANDING, a.update(5, true, 0, false));
        for (int i=6;i<9;i++) assertEquals(LANDING, a.update(i, true, 0, false));
        assertEquals(GROUND, a.update(9, true, 0, false));
    }
    @Test void repeatedRenderPassesCannotConsumeLandingOrAirGrace() {
        var a = new AirborneAnimation();
        for (int i=0;i<100;i++) assertEquals(GROUND, a.update(1, false, -.08, false));
        assertEquals(FALLING, a.update(2, false, -.16, false));
        assertEquals(LANDING, a.update(3, true, 0, false));
        for (int i=0;i<100;i++) assertEquals(LANDING, a.update(3, true, 0, false));
    }
    @Test void singleStepOffGroundDoesNotTriggerLandingAndRejumpInterruptsIt() {
        var a = new AirborneAnimation();
        assertEquals(GROUND, a.update(1, false, -.01, false));
        assertEquals(GROUND, a.update(2, true, 0, false));
        assertEquals(RISING, a.update(3, false, .42, false));
        assertEquals(LANDING, a.update(4, true, 0, false));
        assertEquals(RISING, a.update(5, false, .42, false));
    }
    @Test void flightWaterAndModelResetsDoNotLeaveAStaleLanding() {
        var a = new AirborneAnimation();
        a.update(1, false, .42, false);
        assertEquals(GROUND, a.update(2, false, .3, true));
        assertEquals(GROUND, a.update(3, true, 0, false));
        a.update(4, false, -.1, false);
        a.update(5, false, -.2, false);
        assertEquals(GROUND, a.update(30, true, 0, false));
    }
}
