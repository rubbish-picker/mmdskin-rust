package com.shiroha.mmdskin.mixin.fabric;

import com.shiroha.mmdskin.render.scene.RenderFrameClock;
import net.minecraft.client.multiplayer.ClientPacketListener;
import net.minecraft.network.protocol.game.ClientboundPlayerPositionPacket;
import net.minecraft.network.protocol.game.ClientboundRespawnPacket;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

@Mixin(ClientPacketListener.class)
public abstract class ClientPacketListenerMixin {
    @Inject(method = "handleMovePlayer", at = @At("RETURN"))
    private void mmdskin$afterLocalRelocation(ClientboundPlayerPositionPacket packet, CallbackInfo ci) {
        RenderFrameClock.localPlayerRelocated();
    }

    @Inject(method = "handleRespawn", at = @At("RETURN"))
    private void mmdskin$afterLocalRespawn(ClientboundRespawnPacket packet, CallbackInfo ci) {
        RenderFrameClock.localPlayerRelocated();
    }
}
