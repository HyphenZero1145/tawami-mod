package me.mzy.tawami.minecraft.client.debug;

import me.mzy.tawami.assets.config.TawamiConfig;
import me.mzy.tawami.minecraft.Tawami;
import me.mzy.tawami.simulation.physics.PhysicsWorld;
import net.fabricmc.fabric.api.client.keybinding.v1.KeyBindingHelper;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.option.KeyBinding;
import net.minecraft.client.util.InputUtil;
import net.minecraft.text.Text;

import java.nio.file.Path;

/** Client-thread recorder input and notifications, processed after the physics join. */
public final class PhysicsTraceController {
    private final PhysicsWorld world;
    private final KeyBinding toggleKey;

    public PhysicsTraceController(PhysicsWorld world, TawamiConfig.Diagnostics config, Path outputDirectory) {
        this.world = world;
        world.configureEventTrace(config.physicsEventTrace, outputDirectory);
        world.setDetailedTimingsEnabled(config.physicsDetailedTimings);
        if (config.physicsEventTrace) {
            InputUtil.Key key = resolveKey(config.physicsTraceKey);
            toggleKey = KeyBindingHelper.registerKeyBinding(new KeyBinding(
                    "key.tawami.physics_trace_toggle", key.getCategory(), key.getCode(), "key.categories.misc"));
        } else {
            toggleKey = null;
        }
    }

    private static InputUtil.Key resolveKey(String configured) {
        if (configured != null && !configured.isBlank()) {
            try {
                InputUtil.Key key = InputUtil.fromTranslationKey(configured.trim());
                if (!key.equals(InputUtil.UNKNOWN_KEY)) return key;
            } catch (IllegalArgumentException ignored) {
                // Use the same fallback for unknown names and explicit unknown keys.
            }
            Tawami.LOGGER.warn("Invalid physicsTraceKey '{}'; using F8", configured);
        }
        return InputUtil.fromTranslationKey("key.keyboard.f8");
    }

    public void tick(MinecraftClient client) {
        String notice = world.takeEventTraceWriteNotice();
        if (notice != null) notify(client, notice);
        if (toggleKey == null) return;
        while (toggleKey.wasPressed()) {
            if (client.player == null || client.world == null || client.currentScreen != null) continue;
            boolean wasRecording = world.eventTraceRecording();
            boolean writing = world.eventTraceWriting();
            boolean started = world.toggleEventTrace();
            String message = started
                    ? "Physics trace started. Press " + toggleKey.getBoundKeyLocalizedText().getString() + " to stop."
                    : wasRecording ? "Physics trace stopped; saving..."
                    : writing ? "Physics trace is still saving; please wait."
                    : "Physics trace could not be started.";
            notify(client, message);
        }
    }

    private static void notify(MinecraftClient client, String message) {
        if (client.player != null) client.player.sendMessage(Text.literal("[Tawami] " + message), false);
    }
}
