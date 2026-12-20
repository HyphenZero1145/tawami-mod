package me.mzy.tawami.minecraft.client.command;

import com.mojang.brigadier.arguments.BoolArgumentType;
import com.mojang.brigadier.arguments.StringArgumentType;
import com.mojang.brigadier.builder.LiteralArgumentBuilder;
import com.mojang.brigadier.context.CommandContext;
import me.mzy.tawami.assets.config.TawamiConfig;
import me.mzy.tawami.assets.material.VehiclePaintColor;
import me.mzy.tawami.assets.vehicle.VehicleCatalog;
import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.input.SeatAdjustController;
import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import me.mzy.tawami.minecraft.client.ui.TawamiMenuScreen;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import net.minecraft.client.MinecraftClient;
import me.mzy.tawami.minecraft.client.render.BeamDebugRenderer;
import me.mzy.tawami.minecraft.client.render.LatchDebugRenderer;
import me.mzy.tawami.minecraft.network.VehicleSpawnPayload;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandManager;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandRegistrationCallback;
import net.fabricmc.fabric.api.client.command.v2.FabricClientCommandSource;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.minecraft.command.CommandSource;
import net.minecraft.text.Text;

import java.util.Locale;

/** Client-local vehicle command so suggestions can use this client's asset roots. */
public final class ClientVehicleCommands {
    private ClientVehicleCommands() {
    }

    public static void register(VehicleCatalog catalog) {
        ClientCommandRegistrationCallback.EVENT.register((dispatcher, registryAccess) -> {
            var colorArgument = ClientCommandManager.argument("color", StringArgumentType.string())
                    .suggests((context, builder) -> CommandSource.suggestMatching(
                            VehiclePaintColor.colorNames(), builder))
                    .executes(context -> requestSpawn(
                            context,
                            StringArgumentType.getString(context, "pcFile"),
                            StringArgumentType.getString(context, "color")));
            var pcArgument = ClientCommandManager.argument("pcFile", StringArgumentType.string())
                    .suggests((context, builder) -> CommandSource.suggestMatching(
                            catalog.pcFiles(StringArgumentType.getString(context, "name")), builder))
                    .executes(context -> requestSpawn(
                            context, StringArgumentType.getString(context, "pcFile"), ""))
                    .then(colorArgument);
            var nameArgument = ClientCommandManager.argument("name", StringArgumentType.string())
                    .suggests((context, builder) ->
                            CommandSource.suggestMatching(catalog.vehicleNames(), builder))
                    .executes(context -> requestSpawn(context, ""))
                    .then(pcArgument);
            dispatcher.register(ClientCommandManager.literal("spawnvehicle").then(nameArgument));
            dispatcher.register(ClientCommandManager.literal("tawami")
                    .executes(context -> {
                        TawamiMenuScreen.requestOpen(catalog);
                        return 1;
                    })
                    .then(ClientCommandManager.literal("menu").executes(context -> {
                        TawamiMenuScreen.requestOpen(catalog);
                        return 1;
                    }))
                    .then(ClientCommandManager.literal("ui").executes(context -> {
                        TawamiMenuScreen.requestOpen(catalog);
                        return 1;
                    }))
                    .then(ClientCommandManager.literal("seat")
                            .executes(context -> showSeatOffset(context))
                            .then(ClientCommandManager.literal("on")
                                    .executes(context -> setSeatAdjust(context, true)))
                            .then(ClientCommandManager.literal("off")
                                    .executes(context -> setSeatAdjust(context, false)))
                            .then(ClientCommandManager.literal("reset")
                                    .executes(context -> resetSeatOffset(context))))
                    .then(ClientCommandManager.literal("transmission")
                            .then(ClientCommandManager.literal("sport").executes(context ->
                                    setTransmission(context, ElectricSignals.SHIFT_MODE, true, "Sport mode")))
                            .then(ClientCommandManager.literal("manual").executes(context ->
                                    setTransmission(context, ElectricSignals.SHIFT_MODE, false, "Manual mode")))
                            .then(transmissionAssist("clutch", ElectricSignals.AUTO_CLUTCH))
                            .then(transmissionAssist("rev-match", ElectricSignals.AUTO_REV_MATCH))
                            .then(transmissionAssist("upshift-lift", ElectricSignals.AUTO_UPSHIFT_LIFT)))
                    .then(ClientCommandManager.literal("debug")
                            .then(ClientCommandManager.literal("beams")
                                    .then(ClientCommandManager.literal("on").executes(context -> setBeamDebug(context, true)))
                                    .then(ClientCommandManager.literal("off").executes(context -> setBeamDebug(context, false))))
                            .then(ClientCommandManager.literal("handles")
                                    .then(ClientCommandManager.literal("on").executes(context -> setHandleDebug(context, true)))
                                    .then(ClientCommandManager.literal("off").executes(context -> setHandleDebug(context, false))))));
        });
    }

    private static LiteralArgumentBuilder<FabricClientCommandSource> transmissionAssist(String name, String signal) {
        return ClientCommandManager.literal(name)
                .then(ClientCommandManager.argument("enabled", BoolArgumentType.bool()).executes(context -> {
                    boolean enabled = BoolArgumentType.getBool(context, "enabled");
                    return setTransmission(context, signal, enabled, name + (enabled ? " enabled" : " disabled"));
                }));
    }

    private static int setTransmission(CommandContext<FabricClientCommandSource> context, String signal,
                                       boolean enabled, String feedback) {
        var vehicle = VehicleInputHandler.findControlledVehicle(MinecraftClient.getInstance());
        if (vehicle == null) {
            context.getSource().sendError(Text.literal("Enter a Tawami vehicle first"));
            return 0;
        }
        VehicleInputHandler.setShiftPreference(vehicle.electrics, signal, enabled);
        context.getSource().sendFeedback(Text.literal(feedback));
        return 1;
    }

    private static int setBeamDebug(CommandContext<FabricClientCommandSource> context, boolean enabled) {
        BeamDebugRenderer.setEnabled(enabled);
        context.getSource().sendFeedback(Text.literal("Tawami beam wireframe " + (enabled ? "enabled" : "disabled")));
        return 1;
    }

    private static int setHandleDebug(CommandContext<FabricClientCommandSource> context, boolean enabled) {
        LatchDebugRenderer.setEnabled(enabled);
        context.getSource().sendFeedback(Text.literal(enabled
                ? "Door handle hitboxes shown. Aim at a green outline to use the handle."
                : "Door handle hitboxes hidden."));
        return 1;
    }
    private static int setSeatAdjust(CommandContext<FabricClientCommandSource> context, boolean enabled) {
        MinecraftClient client = MinecraftClient.getInstance();
        if (VehicleInputHandler.findControlledVehicle(client) == null) {
            context.getSource().sendError(Text.literal("Enter a Tawami vehicle first"));
            return 0;
        }
        SeatAdjustController.setActive(client, enabled);
        context.getSource().sendFeedback(Text.literal(enabled
                ? "Seat adjust ON: W/S forward/back, A/D left/right, PageUp/PageDown up/down, Shift = fine, F9 = done"
                : "Seat adjust OFF; offsets are saved"));
        return 1;
    }

    private static int showSeatOffset(CommandContext<FabricClientCommandSource> context) {
        SoftBodyVehicle vehicle = targetVehicle();
        if (vehicle == null) {
            context.getSource().sendError(Text.literal("No Tawami vehicle nearby"));
            return 0;
        }
        TawamiConfig.SeatOffset offset = SeatAdjustController.offsetFor(vehicle);
        context.getSource().sendFeedback(Text.literal(String.format(Locale.ROOT,
                "Seat offset [%s]: forward %+.3f, left %+.3f, up %+.3f blocks. Press F9 while seated to adjust.",
                SeatAdjustController.seriesOf(vehicle), offset.forward, offset.left, offset.up)));
        return 1;
    }

    private static int resetSeatOffset(CommandContext<FabricClientCommandSource> context) {
        SoftBodyVehicle vehicle = targetVehicle();
        if (vehicle == null) {
            context.getSource().sendError(Text.literal("No Tawami vehicle nearby"));
            return 0;
        }
        String series = SeatAdjustController.seriesOf(vehicle);
        boolean removed = SeatAdjustController.resetOffset(vehicle);
        context.getSource().sendFeedback(Text.literal("Seat offset reset for " + series
                + (removed ? "" : " (already default)")));
        return 1;
    }

    private static SoftBodyVehicle targetVehicle() {
        MinecraftClient client = MinecraftClient.getInstance();
        SoftBodyVehicle controlled = VehicleInputHandler.findControlledVehicle(client);
        if (controlled != null) return controlled;
        return client.player == null ? null : ClientVehicleManager.nearestVehicle(client.player, 16.0);
    }

    private static int requestSpawn(CommandContext<FabricClientCommandSource> context, String pcFile) {
        return requestSpawn(context, pcFile, "");
    }

    private static int requestSpawn(CommandContext<FabricClientCommandSource> context, String pcFile, String color) {
        if (!ClientPlayNetworking.canSend(VehicleSpawnPayload.ID)) {
            context.getSource().sendError(Text.literal("The server does not support Tawami vehicle spawning"));
            return 0;
        }
        String canonicalColor = VehiclePaintColor.canonical(color);
        if (canonicalColor == null) {
            context.getSource().sendError(Text.literal("Invalid paint color '" + color
                    + "'. Use a color name or #RRGGBB."));
            return 0;
        }
        String vehicleName = StringArgumentType.getString(context, "name");
        ClientPlayNetworking.send(new VehicleSpawnPayload(vehicleName, pcFile, canonicalColor));
        return 1;
    }
}
