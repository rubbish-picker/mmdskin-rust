package com.shiroha.mmdskin.mixin.fabric;

import com.mojang.blaze3d.systems.RenderSystem;
import com.shiroha.mmdskin.render.scene.InventoryRenderContext;
import net.minecraft.client.gui.GuiGraphics;
import net.minecraft.client.gui.screens.inventory.InventoryScreen;
import net.minecraft.world.entity.LivingEntity;
import org.joml.Quaternionf;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Redirect;

@Mixin(InventoryScreen.class)
public abstract class InventoryScreenMixin {
    @Redirect(
            method = "renderEntityInInventory(Lnet/minecraft/client/gui/GuiGraphics;IIILorg/joml/Quaternionf;Lorg/joml/Quaternionf;Lnet/minecraft/world/entity/LivingEntity;)V",
            at = @At(value = "INVOKE", target = "Lcom/mojang/blaze3d/systems/RenderSystem;runAsFancy(Ljava/lang/Runnable;)V", remap = false))
    private static void mmdskin$inventoryEntityPass(Runnable rendering, GuiGraphics graphics,
            int x, int y, int scale, Quaternionf rotation, Quaternionf cameraRotation, LivingEntity entity) {
        RenderSystem.runAsFancy(() -> InventoryRenderContext.render(entity, rendering));
    }
}
