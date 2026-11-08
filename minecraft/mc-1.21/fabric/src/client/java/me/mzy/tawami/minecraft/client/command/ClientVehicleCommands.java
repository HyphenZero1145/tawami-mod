package me.mzy.tawami.minecraft.client.command;

import com.mojang.brigadier.arguments.StringArgumentType;
import com.mojang.brigadier.context.CommandContext;
import me.mzy.tawami.assets.vehicle.VehicleCatalog;
import me.mzy.tawami.minecraft.client.TawamiClient;
import me.mzy.tawami.minecraft.client.render.BeamDebugRenderer;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.minecraft.network.VehicleSpawnPayload;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandManager;
import net.fabricmc.fabric.api.client.command.v2.ClientCommandRegistrationCallback;
import net.fabricmc.fabric.api.client.command.v2.FabricClientCommandSource;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.minecraft.command.CommandSource;
import net.minecraft.text.Text;

/** Client-local vehicle command so suggestions can use this client's asset roots. */
public final class ClientVehicleCommands {
    private ClientVehicleCommands() {
    }

    public static void register(VehicleCatalog catalog) {
        ClientCommandRegistrationCallback.EVENT.register((dispatcher, registryAccess) -> {
            var pcArgument = ClientCommandManager.argument("pcFile", StringArgumentType.string())
                    .suggests((context, builder) -> CommandSource.suggestMatching(
                            catalog.pcFiles(StringArgumentType.getString(context, "name")), builder))
                    .executes(context -> requestSpawn(
                            context, StringArgumentType.getString(context, "pcFile")));
            var nameArgument = ClientCommandManager.argument("name", StringArgumentType.string())
                    .suggests((context, builder) ->
                            CommandSource.suggestMatching(catalog.vehicleNames(), builder))
                    .executes(context -> requestSpawn(context, ""))
                    .then(pcArgument);
            dispatcher.register(ClientCommandManager.literal("spawnvehicle").then(nameArgument));
            dispatcher.register(ClientCommandManager.literal("tawami")
                    .then(ClientCommandManager.literal("debug")
                            .then(ClientCommandManager.literal("beams")
                                    .then(ClientCommandManager.literal("on").executes(context -> setBeamDebug(context, true)))
                                    .then(ClientCommandManager.literal("off").executes(context -> setBeamDebug(context, false))))));
            dispatcher.register(ClientCommandManager.literal("tawamilimiter")
                    .then(ClientCommandManager.literal("soft").executes(context->requestLimiter(context,2,"SOFT")))
                    .then(ClientCommandManager.literal("hard").executes(context->requestLimiter(context,1,"HARD")))
                    .then(ClientCommandManager.literal("authored").executes(context->requestLimiter(context,0,"authored"))));
        });
    }

    private static int setBeamDebug(CommandContext<FabricClientCommandSource> context, boolean enabled) {
        BeamDebugRenderer.setEnabled(enabled);
        context.getSource().sendFeedback(Text.literal("Tawami beam wireframe " + (enabled ? "enabled" : "disabled")));
        return 1;
    }
    private static int requestLimiter(CommandContext<FabricClientCommandSource> context,int value,String label) {
        var vehicles=TawamiClient.PHYSICS_WORLD.vehicles;
        if(vehicles.isEmpty()) {
            context.getSource().sendError(Text.literal("No HUD vehicle available"));return 0;
        }
        // Client writes only the synchronized electric bus; physics consumes its snapshot.
        vehicles.getFirst().electrics.set(ElectricSignals.LIMITER_MODE_OVERRIDE,value);
        context.getSource().sendFeedback(Text.literal("HUD vehicle limiter requested: "+label+" (temporary; vehicle reset clears override)"));
        return 1;
    }

    private static int requestSpawn(CommandContext<FabricClientCommandSource> context, String pcFile) {
        if (!ClientPlayNetworking.canSend(VehicleSpawnPayload.ID)) {
            context.getSource().sendError(Text.literal("The server does not support Tawami vehicle spawning"));
            return 0;
        }
        String vehicleName = StringArgumentType.getString(context, "name");
        ClientPlayNetworking.send(new VehicleSpawnPayload(vehicleName, pcFile));
        return 1;
    }
}
