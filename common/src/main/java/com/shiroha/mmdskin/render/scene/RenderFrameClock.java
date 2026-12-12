package com.shiroha.mmdskin.render.scene;

import com.shiroha.mmdskin.player.runtime.FirstPersonManager;
import net.minecraft.client.Minecraft;
import net.minecraft.client.multiplayer.ClientLevel;
import net.minecraft.client.player.LocalPlayer;

/** One identity for an actual GameRenderer frame, including world and inventory passes. */
public final class RenderFrameClock {
    private static long frameId = -1;
    private static long localDiscontinuityVersion;
    private static LocalPlayer lastPlayer;
    private static ClientLevel lastLevel;
    private static boolean localBodyHidden;

    private RenderFrameClock() {}

    public static void beginFrame() {
        ++frameId;
        Minecraft mc = Minecraft.getInstance();
        boolean hidden = mc.player != null && mc.options.getCameraType().isFirstPerson()
                && !FirstPersonManager.shouldRenderFirstPerson()
                && !FirstPersonManager.vrRuntime().isLocalPlayerInVr();
        if (mc.player != lastPlayer || mc.level != lastLevel || (localBodyHidden && !hidden)) {
            ++localDiscontinuityVersion;
        }
        lastPlayer = mc.player;
        lastLevel = mc.level;
        localBodyHidden = hidden;
    }

    public static long currentFrameId() { return frameId; }
    public static long localDiscontinuityVersion() { return localDiscontinuityVersion; }
    public static boolean localWorldBodyHidden() { return localBodyHidden; }

    /** Called after an authoritative local teleport/respawn packet has applied. */
    public static void localPlayerRelocated() { ++localDiscontinuityVersion; }
}
