package me.mzy.tawami.minecraft.client.physics;

import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.debug.PhysicsTraceController;
import me.mzy.tawami.minecraft.client.hud.ClientVehicleHudRenderer;
import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import me.mzy.tawami.minecraft.client.render.BeamDebugRenderer;
import me.mzy.tawami.simulation.physics.AsyncPhysicsScheduler;
import me.mzy.tawami.simulation.physics.PhysicsWorld;
import net.minecraft.client.MinecraftClient;
import net.minecraft.text.Text;

/** Owns client-tick ordering around the asynchronous physics barrier. */
public final class ClientPhysicsLoop {
    private static final double DELTA_TIME = 0.05;
    private final PhysicsWorld world;
    private final AsyncPhysicsScheduler scheduler;
    private final VehicleInputHandler input;
    private final PhysicsTraceController trace;
    private long lastOverrunNoticeNanos;
    private boolean failureReported;
    private double lastTotalMs;

    public ClientPhysicsLoop(PhysicsWorld world, AsyncPhysicsScheduler scheduler,
                             VehicleInputHandler input, PhysicsTraceController trace) {
        this.world = world;
        this.scheduler = scheduler;
        this.input = input;
        this.trace = trace;
    }

    public void tick(MinecraftClient client) {
        AsyncPhysicsScheduler.Completion completion = scheduler.finishPreviousStep();
        if (completion != null) {
            if (completion.timings() != null) lastTotalMs = completion.timings()[0];
            reportCompletion(client, completion);
        }
        trace.tick(client);

        // Lifecycle changes and HUD reads are safe only after the worker joined.
        ClientVehicleManager.update(client);
        if (client.world == null || world.vehicles.isEmpty()) lastTotalMs = 0.0;
        ClientVehicleHudRenderer.publish(client, lastTotalMs);
        BeamDebugRenderer.publish(world.vehicles);
        world.checkAutomaticTrace(client.player != null && client.world != null);
        if (client.player == null || client.world == null || scheduler.failure() != null) return;

        input.tick(client);
        // Host capture runs here; workers then own the numerical substeps.
        if (!world.vehicles.isEmpty()) scheduler.startStep(DELTA_TIME);
    }

    private void reportCompletion(MinecraftClient client, AsyncPhysicsScheduler.Completion completion) {
        if (completion.failure() != null && !failureReported) {
            failureReported = true;
            Tawami.LOGGER.error("Asynchronous Tawami physics stopped after a worker failure", completion.failure());
            notify(client, "Physics worker failed; simulation stopped. Check latest.log.");
        } else if (completion.overBudget()) {
            long now = System.nanoTime();
            if (now - lastOverrunNoticeNanos < 5_000_000_000L) return;
            lastOverrunNoticeNanos = now;
            double totalMs = completion.timings()[0];
            Tawami.LOGGER.error("Tawami physics step exceeded the 50 ms tick budget: {} ms (tick waited {} ms)",
                    String.format("%.2f", totalMs), String.format("%.2f", completion.waitMs()));
            notify(client, String.format("Physics overrun: %.2f ms (tick barrier %.2f ms)",
                    totalMs, completion.waitMs()));
        }
    }

    private static void notify(MinecraftClient client, String message) {
        if (client.player != null) client.player.sendMessage(Text.literal("[Tawami] " + message), false);
    }
}
