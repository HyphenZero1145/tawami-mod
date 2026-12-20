package me.mzy.tawami.minecraft.client.input;

import me.mzy.tawami.assets.config.TawamiConfig;
import me.mzy.tawami.minecraft.client.config.TawamiConfigManager;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import net.fabricmc.fabric.api.client.keybinding.v1.KeyBindingHelper;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.option.KeyBinding;
import net.minecraft.client.util.InputUtil;
import net.minecraft.text.Text;
import org.lwjgl.glfw.GLFW;

import java.util.Locale;

/**
 * Interactive first-person driver seat adjustment.
 *
 * <p>While riding a Tawami vehicle the player presses F9 (or runs
 * {@code /tawami seat on}) to enter adjustment mode: W/S moves the eye
 * forward/back, A/D moves it left/right and PageUp/PageDown moves it up/down.
 * Hold Shift for fine steps. Driving inputs are suppressed while the mode is
 * active. Offsets are stored per vehicle series (the root part name) in
 * {@code config/tawami.json} under {@code seatOffsets}.
 */
public final class SeatAdjustController {
    /** Default toggle key; also registered as a rebindable key binding. */
    public static final int TOGGLE_KEY = GLFW.GLFW_KEY_F9;
    /** Blocks moved per client tick while a direction key is held. */
    static final double STEP = 0.01;
    /** Blocks moved per client tick while Shift is held. */
    static final double FINE_STEP = 0.002;
    private static final int SAVE_INTERVAL_TICKS = 10;

    private static volatile boolean active;
    private static KeyBinding toggleKeyBinding;
    private static boolean saveDirty;
    private static int ticksSinceSave;
    private static int lastStepForward;
    private static int lastStepLeft;
    private static int lastStepUp;

    private SeatAdjustController() {
    }

    public static void registerKeyBinding() {
        toggleKeyBinding = KeyBindingHelper.registerKeyBinding(new KeyBinding(
                "key.tawami.seat_adjust", InputUtil.Type.KEYSYM, TOGGLE_KEY, "key.categories.misc"));
    }

    public static boolean isActive() {
        return active;
    }

    /** True while the local player is riding a Tawami vehicle and adjustment mode is on. */
    public static boolean isAdjusting(MinecraftClient client) {
        return active && client != null && VehicleInputHandler.findControlledVehicle(client) != null;
    }

    /** Canonical series key for a vehicle (its root part name, e.g. {@code sunburst2}). */
    public static String seriesOf(SoftBodyVehicle vehicle) {
        if (vehicle == null || vehicle.flexbodies == null) return "";
        return TawamiConfig.seatSeriesKey(vehicle.flexbodies.vehicleNamespace);
    }

    /** Current saved offset for the vehicle's series, or a fresh zero offset. */
    public static TawamiConfig.SeatOffset offsetFor(SoftBodyVehicle vehicle) {
        String series = seriesOf(vehicle);
        if (series.isEmpty() || !TawamiConfigManager.isInitialized()) {
            return new TawamiConfig.SeatOffset();
        }
        TawamiConfig.SeatOffset offset = TawamiConfigManager.get().seatOffset(series);
        return offset == null ? new TawamiConfig.SeatOffset() : offset;
    }

    public static boolean hasSavedOffset(SoftBodyVehicle vehicle) {
        String series = seriesOf(vehicle);
        return !series.isEmpty() && TawamiConfigManager.isInitialized()
                && TawamiConfigManager.get().seatOffset(series) != null;
    }

    /** Toggles adjustment mode, reporting the result in chat. */
    public static void toggle(MinecraftClient client) {
        if (!active && VehicleInputHandler.findControlledVehicle(client) == null) {
            notify(client, message(client,
                    "Enter a Tawami vehicle first, then press F9 to adjust the seat",
                    "请先进入 Tawami 车辆，再按 F9 调整座椅"));
            return;
        }
        if (setActive(client, !active)) {
            notify(client, active
                    ? message(client,
                    "Seat adjust ON: W/S forward/back, A/D left/right, PageUp/PageDown up/down, Shift = fine, F9 = done",
                    "座椅调整已开启：W/S 前后，A/D 左右，PageUp/PageDown 上下，按住 Shift 精细调整，再按 F9 完成")
                    : message(client, "Seat adjust saved", "座椅调整已完成并保存"));
        }
    }

    /**
     * Enables or disables adjustment mode. Enabling requires riding a Tawami
     * vehicle; disabling saves the current offsets immediately.
     */
    public static boolean setActive(MinecraftClient client, boolean enabled) {
        boolean next = enabled && client != null && VehicleInputHandler.findControlledVehicle(client) != null;
        if (!enabled) {
            saveNow();
        }
        active = next;
        resetLastStep();
        return next == enabled;
    }

    /** Clears the saved offset for the vehicle's series and saves the config. */
    public static boolean resetOffset(SoftBodyVehicle vehicle) {
        String series = seriesOf(vehicle);
        if (series.isEmpty() || !TawamiConfigManager.isInitialized()) return false;
        boolean removed = TawamiConfigManager.get().clearSeatOffset(series);
        if (removed) {
            TawamiConfigManager.save();
        }
        return removed;
    }

    /** Client tick hook: handles the toggle key and held movement keys. */
    public static void tick(MinecraftClient client) {
        if (toggleKeyBinding != null) {
            while (toggleKeyBinding.wasPressed()) {
                toggle(client);
            }
        }
        if (!active) return;
        SoftBodyVehicle vehicle = VehicleInputHandler.findControlledVehicle(client);
        if (vehicle == null) {
            // Leaving the vehicle ends adjustment mode so driving controls come back.
            setActive(client, false);
            return;
        }
        if (client.currentScreen != null) {
            return;
        }
        long window = client.getWindow().getHandle();
        int forward = (down(window, GLFW.GLFW_KEY_W) ? 1 : 0) - (down(window, GLFW.GLFW_KEY_S) ? 1 : 0);
        int left = (down(window, GLFW.GLFW_KEY_A) ? 1 : 0) - (down(window, GLFW.GLFW_KEY_D) ? 1 : 0);
        int up = (down(window, GLFW.GLFW_KEY_PAGE_UP) ? 1 : 0) - (down(window, GLFW.GLFW_KEY_PAGE_DOWN) ? 1 : 0);
        if (forward == 0 && left == 0 && up == 0) {
            if (saveDirty) {
                ticksSinceSave++;
                if (ticksSinceSave >= SAVE_INTERVAL_TICKS) saveNow();
            }
            return;
        }
        String series = seriesOf(vehicle);
        if (series.isEmpty()) return;
        boolean fine = down(window, GLFW.GLFW_KEY_LEFT_SHIFT) || down(window, GLFW.GLFW_KEY_RIGHT_SHIFT);
        double step = fine ? FINE_STEP : STEP;
        TawamiConfig config = TawamiConfigManager.get();
        TawamiConfig.SeatOffset offset = config.seatOffsetOrCreate(series);
        if (offset == null) return;
        offset.forward = step(offset.forward, forward, step);
        offset.left = step(offset.left, left, step);
        offset.up = step(offset.up, up, step);
        lastStepForward = forward;
        lastStepLeft = left;
        lastStepUp = up;
        saveDirty = true;
        ticksSinceSave++;
        if (ticksSinceSave >= SAVE_INTERVAL_TICKS) saveNow();
    }

    /** Last movement direction applied this tick (+1/-1/0), for HUD hints. */
    public static int lastStepForward() {
        return lastStepForward;
    }

    public static int lastStepLeft() {
        return lastStepLeft;
    }

    public static int lastStepUp() {
        return lastStepUp;
    }

    private static void resetLastStep() {
        lastStepForward = 0;
        lastStepLeft = 0;
        lastStepUp = 0;
    }

    private static double step(double current, int direction, double step) {
        if (direction == 0) return current;
        double value = current + direction * step;
        value = Math.round(value * 1000.0) / 1000.0;
        return Math.max(-TawamiConfig.MAX_SEAT_OFFSET, Math.min(TawamiConfig.MAX_SEAT_OFFSET, value));
    }

    private static void saveNow() {
        if (TawamiConfigManager.isInitialized()) {
            TawamiConfigManager.save();
        }
        saveDirty = false;
        ticksSinceSave = 0;
    }

    private static boolean down(long window, int key) {
        return InputUtil.isKeyPressed(window, key);
    }

    private static boolean chinese(MinecraftClient client) {
        return client != null && client.options != null && client.options.language != null
                && client.options.language.toLowerCase(Locale.ROOT).startsWith("zh");
    }

    private static String message(MinecraftClient client, String en, String zh) {
        return chinese(client) ? zh : en;
    }

    private static void notify(MinecraftClient client, String text) {
        if (client != null && client.player != null) {
            client.player.sendMessage(Text.literal("[Tawami] " + text), true);
        }
    }
}