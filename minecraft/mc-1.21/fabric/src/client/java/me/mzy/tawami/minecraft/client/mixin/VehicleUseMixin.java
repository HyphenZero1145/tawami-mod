package me.mzy.tawami.minecraft.client.mixin;

import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import net.minecraft.client.MinecraftClient;
import org.spongepowered.asm.mixin.Mixin;
import org.spongepowered.asm.mixin.Unique;
import org.spongepowered.asm.mixin.injection.At;
import org.spongepowered.asm.mixin.injection.Inject;
import org.spongepowered.asm.mixin.injection.callback.CallbackInfo;

@Mixin(MinecraftClient.class)
public class VehicleUseMixin {
    @Unique
    private boolean tawami$latchUseHeld;

    @Inject(method = "handleInputEvents", at = @At("HEAD"))
    private void tawami$releaseLatchUse(CallbackInfo ci) {
        MinecraftClient client = (MinecraftClient) (Object) this;
        if (!client.options.useKey.isPressed()) tawami$latchUseHeld = false;
    }

    @Inject(method = "doItemUse", at = @At("HEAD"), cancellable = true)
    private void tawami$consumeVehicleUse(CallbackInfo ci) {
        MinecraftClient client = (MinecraftClient) (Object) this;
        if (tawami$latchUseHeld || VehicleInputHandler.tryVehicleLatchFromUse(client)) {
            tawami$latchUseHeld = client.options.useKey.isPressed();
            ci.cancel();
        } else if (VehicleInputHandler.tryVehicleEnterFromUse(client)) {
            ci.cancel();
        }
    }
}
