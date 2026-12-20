package me.mzy.tawami.minecraft.client.ui;

import me.mzy.tawami.assets.config.TawamiConfig;
import me.mzy.tawami.assets.material.VehiclePaintColor;
import me.mzy.tawami.assets.vehicle.VehicleCatalog;
import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.TawamiClient;
import me.mzy.tawami.minecraft.client.config.TawamiConfigManager;
import me.mzy.tawami.minecraft.client.input.VehicleInputHandler;
import me.mzy.tawami.minecraft.client.render.BeamDebugRenderer;
import me.mzy.tawami.minecraft.client.render.LatchDebugRenderer;
import me.mzy.tawami.minecraft.network.VehicleSpawnPayload;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.lights.VehicleLighting;
import net.fabricmc.fabric.api.client.networking.v1.ClientPlayNetworking;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.client.gui.screen.Screen;
import net.minecraft.client.gui.widget.ButtonWidget;
import net.minecraft.client.gui.widget.SliderWidget;
import net.minecraft.client.gui.widget.TextFieldWidget;
import net.minecraft.text.Text;

import java.util.List;
import java.util.Locale;
import java.util.function.Consumer;

/**
 * Minecraft-native menu integrating spawning, paint selection, transmission,
 * lights, debug toggles, gamepad settings and live collision softness tuning.
 * Commands remain available alongside this screen.
 */
public final class TawamiMenuScreen extends Screen {
    private static volatile boolean openRequested;
    private static volatile VehicleCatalog pendingCatalog;

    /** Queues opening after the current chat/command or key screen transition finishes. */
    public static void requestOpen(VehicleCatalog catalog) {
        if (catalog != null) {
            pendingCatalog = catalog;
            openRequested = true;
        }
    }

    /** Client-tick hook that opens a queued menu once no other screen is active. */
    public static void tickPendingOpen(net.minecraft.client.MinecraftClient client) {
        if (!openRequested || client.player == null || client.currentScreen != null) return;
        VehicleCatalog catalog = pendingCatalog;
        if (catalog == null) {
            openRequested = false;
            return;
        }
        openRequested = false;
        pendingCatalog = null;
        client.setScreen(new TawamiMenuScreen(catalog));
        me.mzy.tawami.minecraft.Tawami.LOGGER.info("Opened Tawami menu screen");
    }

    private enum Page {
        SPAWN("Spawn"),
        VEHICLE("Vehicle"),
        LIGHTS("Lights"),
        DEBUG("Debug"),
        SETTINGS("Settings");

        final String label;

        Page(String label) {
            this.label = label;
        }
    }

    private static final int ROW_HEIGHT = 20;
    private static final int ROW_STEP = 24;
    private static final int TEXT = 0xFFFFFF;
    private static final int MUTED = 0xA0A0A0;
    private static final int OK = 0x66FF88;
    private static final int ERROR = 0xFF6666;

    private final VehicleCatalog catalog;
    private final List<String> colorNames = VehiclePaintColor.colorNames();
    private Page page = Page.SPAWN;
    private int vehicleIndex;
    private int pcIndex;
    private int colorIndex;
    private int latchIndex;
    private String hexInput = "";
    private String status = "";
    private boolean statusError;
    private boolean detailedTimings;
    private TextFieldWidget hexField;
    private int left;
    private int top;
    private int contentWidth;
    private int contentTop;
    private int statusY;

    public TawamiMenuScreen(VehicleCatalog catalog) {
        super(Text.literal("Tawami Menu"));
        this.catalog = catalog;
        this.detailedTimings = TawamiConfigManager.get().diagnostics.physicsDetailedTimings;
    }

    @Override
    protected void init() {
        int panelHeight = 248;
        contentWidth = Math.min(420, Math.max(220, this.width - 12));
        left = (this.width - contentWidth) / 2;
        top = Math.max(4, (this.height - panelHeight) / 2);
        contentTop = top + 44;
        statusY = Math.min(this.height - 10, top + 232);
        clearChildren();
        hexField = null;
        buildTabs();
        switch (page) {
            case SPAWN -> buildSpawnPage();
            case VEHICLE -> buildVehiclePage();
            case LIGHTS -> buildLightsPage();
            case DEBUG -> buildDebugPage();
            case SETTINGS -> buildSettingsPage();
        }
    }

    @Override
    public boolean shouldPause() {
        return false;
    }

    @Override
    public void removed() {
        super.removed();
        TawamiConfigManager.save();
    }

    private void rebuild() {
        init();
    }

    private void buildTabs() {
        Page[] pages = Page.values();
        int tabWidth = contentWidth / pages.length;
        int x = left;
        for (Page tab : pages) {
            int width = tab == pages[pages.length - 1] ? left + contentWidth - x : tabWidth;
            ButtonWidget button = ButtonWidget.builder(Text.literal(tab == page ? "[" + tab.label + "]" : tab.label),
                    ignored -> {
                        page = tab;
                        rebuild();
                    }).dimensions(x, top + 15, width - 1, ROW_HEIGHT).build();
            button.active = tab != page;
            addDrawableChild(button);
            x += tabWidth;
        }
    }

    private void buildSpawnPage() {
        List<String> vehicles = catalog.vehicleNames();
        int y = contentTop;
        int arrow = 22;
        String vehicleName = selectedVehicleName();
        addButton("<", left, y, arrow, ROW_HEIGHT, vehicles.size() > 1,
                () -> cycleVehicle(-1));
        addButton(vehicleName.isEmpty() ? "No vehicles found" : vehicleName,
                left + arrow + 2, y, contentWidth - (arrow + 2) * 2 - 4, ROW_HEIGHT, vehicles.size() > 1,
                () -> cycleVehicle(1));
        addButton(">", left + contentWidth - arrow, y, arrow, ROW_HEIGHT, vehicles.size() > 1,
                () -> cycleVehicle(1));
        y += ROW_STEP;

        List<String> pcs = catalog.pcFiles(vehicleName);
        String pcName = selectedPcFile(pcs);
        addButton("<", left, y, arrow, ROW_HEIGHT, pcs.size() > 1,
                () -> cyclePc(pcs, -1));
        addButton(pcs.isEmpty() ? "(default config)" : (pcName.isEmpty() ? "(default config)" : pcName),
                left + arrow + 2, y, contentWidth - (arrow + 2) * 2 - 4, ROW_HEIGHT, pcs.size() > 1,
                () -> cyclePc(pcs, 1));
        addButton(">", left + contentWidth - arrow, y, arrow, ROW_HEIGHT, pcs.size() > 1,
                () -> cyclePc(pcs, 1));
        y += ROW_STEP;

        String colorName = selectedColorName();
        addButton("<", left, y, arrow, ROW_HEIGHT, colorNames.size() > 1,
                () -> cycleColor(-1));
        addButton("Paint: " + colorName, left + arrow + 2, y,
                contentWidth - (arrow + 2) * 2 - 4, ROW_HEIGHT, colorNames.size() > 1,
                () -> cycleColor(1));
        addButton(">", left + contentWidth - arrow, y, arrow, ROW_HEIGHT, colorNames.size() > 1,
                () -> cycleColor(1));
        y += ROW_STEP;

        TextFieldWidget field = new TextFieldWidget(textRenderer, left, y, contentWidth - 54, ROW_HEIGHT,
                Text.literal("Hex color"));
        field.setMaxLength(12);
        field.setPlaceholder(Text.literal("#RRGGBB (optional override)"));
        field.setText(hexInput);
        field.setChangedListener(value -> hexInput = value);
        hexField = field;
        addDrawableChild(field);
        addButton("Clear", left + contentWidth - 50, y, 50, ROW_HEIGHT, !hexInput.isEmpty(), () -> {
            hexInput = "";
            if (hexField != null) hexField.setText("");
        });
        y += ROW_STEP;

        addButton("Spawn Vehicle", left, y, contentWidth, ROW_HEIGHT, !vehicleName.isEmpty(),
                () -> spawnVehicle(vehicleName, pcName));
    }

    private void buildVehiclePage() {
        SoftBodyVehicle vehicle = targetVehicle();
        boolean hasVehicle = vehicle != null;
        int y = contentTop;
        int half = contentWidth / 2 - 2;
        boolean sport = hasVehicle && isSportMode(vehicle);
        addButton((sport ? "• " : "") + "Sport", left, y, half, ROW_HEIGHT, hasVehicle, () -> {
            SoftBodyVehicle target = targetVehicle();
            if (target != null) {
                VehicleInputHandler.setShiftPreference(target.electrics, ElectricSignals.SHIFT_MODE, true);
                setStatus("Transmission: Sport mode", false);
            }
            rebuild();
        });
        addButton((!sport ? "• " : "") + "Manual", left + half + 4, y, half, ROW_HEIGHT, hasVehicle, () -> {
            SoftBodyVehicle target = targetVehicle();
            if (target != null) {
                VehicleInputHandler.setShiftPreference(target.electrics, ElectricSignals.SHIFT_MODE, false);
                setStatus("Transmission: Manual mode", false);
            }
            rebuild();
        });
        y += ROW_STEP;

        int third = (contentWidth - 8) / 3;
        addButton(assistLabel(vehicle, ElectricSignals.AUTO_CLUTCH, "Clutch"), left, y, third,
                ROW_HEIGHT, hasVehicle, () -> toggleAssist(ElectricSignals.AUTO_CLUTCH, "Auto clutch"));
        addButton(assistLabel(vehicle, ElectricSignals.AUTO_REV_MATCH, "RevMatch"), left + third + 4, y,
                third, ROW_HEIGHT, hasVehicle, () -> toggleAssist(ElectricSignals.AUTO_REV_MATCH, "Rev match"));
        addButton(assistLabel(vehicle, ElectricSignals.AUTO_UPSHIFT_LIFT, "UpshiftLift"),
                left + (third + 4) * 2, y, contentWidth - (third + 4) * 2, ROW_HEIGHT, hasVehicle,
                () -> toggleAssist(ElectricSignals.AUTO_UPSHIFT_LIFT, "Upshift lift"));
        y += ROW_STEP;

        float softness = hasVehicle
                ? vehicle.collisionSoftness()
                : (float) TawamiConfigManager.get().collision.softness;
        softness = Math.max(SoftBodyVehicle.COLLISION_SOFTNESS_MIN,
                Math.min(SoftBodyVehicle.COLLISION_SOFTNESS_MAX, softness));
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT,
                SoftBodyVehicle.COLLISION_SOFTNESS_MIN, SoftBodyVehicle.COLLISION_SOFTNESS_MAX,
                softness, "Collision Softness / 碰撞软硬", "%.2fx", false, value -> {
            TawamiConfigManager.get().collision.softness = value;
            SoftBodyVehicle target = targetVehicle();
            if (target != null) target.setCollisionSoftness(value);
        }));
        y += ROW_STEP;

        addButton("Hard 0.75x", left, y, third, ROW_HEIGHT, true,
                () -> applyTuningPreset(0.75f));
        addButton("BeamNG 1.0x", left + third + 4, y, third, ROW_HEIGHT, true,
                () -> applyTuningPreset(1.0f));
        addButton("Soft 1.5x", left + (third + 4) * 2, y, contentWidth - (third + 4) * 2,
                ROW_HEIGHT, true, () -> applyTuningPreset(1.5f));
        y += ROW_STEP;

        List<SoftBodyVehicle.LatchHandle> latches = hasVehicle ? vehicle.latchHandles() : List.of();
        if (!latches.isEmpty()) {
            int index = Math.floorMod(latchIndex, latches.size());
            SoftBodyVehicle.LatchHandle handle = latches.get(index);
            String group = handle.latchGroup() == null || handle.latchGroup().isBlank()
                    ? "Latch " + (index + 1) : handle.latchGroup();
            int toggleWidth = latches.size() > 1 ? contentWidth - 66 : contentWidth;
            addButton("Toggle " + group, left, y, toggleWidth, ROW_HEIGHT, true, () -> {
                SoftBodyVehicle target = targetVehicle();
                if (target != null && !target.latchHandles().isEmpty()) {
                    int current = Math.floorMod(latchIndex, target.latchHandles().size());
                    target.queueLatchToggle(target.latchHandles().get(current));
                    setStatus("Latch toggled: " + group, false);
                }
                rebuild();
            });
            if (latches.size() > 1) {
                addButton("Next", left + toggleWidth + 4, y, 62, ROW_HEIGHT, true, () -> {
                    latchIndex = Math.floorMod(latchIndex + 1, latches.size());
                    rebuild();
                });
            }
            y += ROW_STEP;
        }

        addButton("Reset Vehicle", left, y, contentWidth, ROW_HEIGHT,
                hasVehicle && client != null && client.player != null, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) {
                        VehicleInputHandler.resetControlledVehicleAtPlayer(client, target);
                        setStatus("Vehicle reset at player", false);
                    }
                    rebuild();
                });
    }

    private void buildLightsPage() {
        SoftBodyVehicle vehicle = targetVehicle();
        boolean hasVehicle = vehicle != null;
        VehicleLighting lighting = hasVehicle ? vehicle.lighting : null;
        int y = contentTop;
        addButton("Headlights: " + headlightLabel(lighting), left, y, contentWidth, ROW_HEIGHT,
                hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleHeadlights();
                    rebuild();
                });
        y += ROW_STEP;

        int half = contentWidth / 2 - 2;
        boolean leftOn = lighting != null && lighting.indicator() == VehicleLighting.INDICATOR_LEFT;
        boolean rightOn = lighting != null && lighting.indicator() == VehicleLighting.INDICATOR_RIGHT;
        addButton("Left Indicator: " + (leftOn ? "ON" : "OFF"), left, y, half, ROW_HEIGHT,
                hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleLeftIndicator();
                    rebuild();
                });
        addButton("Right Indicator: " + (rightOn ? "ON" : "OFF"), left + half + 4, y, half,
                ROW_HEIGHT, hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleRightIndicator();
                    rebuild();
                });
        y += ROW_STEP;

        boolean hazardOn = lighting != null && lighting.indicator() == VehicleLighting.INDICATOR_HAZARD;
        boolean fogOn = lighting != null && lighting.isFogOn();
        addButton("Hazard: " + (hazardOn ? "ON" : "OFF"), left, y, half, ROW_HEIGHT,
                hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleHazard();
                    rebuild();
                });
        addButton("Fog: " + (fogOn ? "ON" : "OFF"), left + half + 4, y, half, ROW_HEIGHT,
                hasVehicle, () -> {
                    SoftBodyVehicle target = targetVehicle();
                    if (target != null) target.lighting.toggleFog();
                    rebuild();
                });
    }

    private void buildDebugPage() {
        int y = contentTop;
        addButton("Beam Wireframes: " + onOff(BeamDebugRenderer.isEnabled()), left, y, contentWidth,
                ROW_HEIGHT, true, () -> {
                    BeamDebugRenderer.setEnabled(!BeamDebugRenderer.isEnabled());
                    rebuild();
                });
        y += ROW_STEP;
        addButton("Latch Hitboxes: " + onOff(LatchDebugRenderer.isEnabled()), left, y, contentWidth,
                ROW_HEIGHT, true, () -> {
                    LatchDebugRenderer.setEnabled(!LatchDebugRenderer.isEnabled());
                    rebuild();
                });
        y += ROW_STEP;
        String trace = TawamiClient.PHYSICS_WORLD.eventTraceRecording() ? "RECORDING"
                : TawamiClient.PHYSICS_WORLD.eventTraceWriting() ? "SAVING..." : "OFF";
        addButton("Physics Trace: " + trace, left, y, contentWidth, ROW_HEIGHT, true, () -> {
            boolean recording = TawamiClient.PHYSICS_WORLD.eventTraceRecording();
            boolean writing = TawamiClient.PHYSICS_WORLD.eventTraceWriting();
            boolean started = TawamiClient.PHYSICS_WORLD.toggleEventTrace();
            setStatus(started ? "Physics trace started"
                    : recording ? "Physics trace stopped; saving..."
                    : writing ? "Physics trace is still saving" : "Physics trace unavailable", false);
            rebuild();
        });
        y += ROW_STEP;
        addButton("Detailed Timings: " + onOff(detailedTimings), left, y, contentWidth,
                ROW_HEIGHT, true, () -> {
                    detailedTimings = !detailedTimings;
                    TawamiConfigManager.get().diagnostics.physicsDetailedTimings = detailedTimings;
                    TawamiClient.PHYSICS_WORLD.setDetailedTimingsEnabled(detailedTimings);
                    TawamiConfigManager.save();
                    rebuild();
                });
        y += ROW_STEP;

        float contactRelaxation = (float) TawamiConfigManager.get().collision.relaxation;
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT, 0.05f, 1.0f,
                contactRelaxation, "Contact Relaxation", "%.2f", true, value -> {
            TawamiConfigManager.get().collision.relaxation = value;
            TawamiClient.PHYSICS_WORLD.setContactRelaxation(value);
        }));
        y += ROW_STEP;

        float plasticRelaxation = (float) TawamiConfigManager.get().collision.plasticRelaxation;
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT, 0.05f, 1.0f,
                plasticRelaxation, "Plastic Relaxation", "%.2f", true, value -> {
            TawamiConfigManager.get().collision.plasticRelaxation = value;
            TawamiClient.PHYSICS_WORLD.setPlasticRelaxation(value);
        }));
    }

    private void buildSettingsPage() {
        TawamiConfig config = TawamiConfigManager.get();
        TawamiConfig.Gamepad gamepad = config.gamepad;
        int y = contentTop;
        boolean enabled = !Boolean.FALSE.equals(gamepad.enabled);
        addButton("Gamepad: " + onOff(enabled), left, y, contentWidth, ROW_HEIGHT, true, () -> {
            TawamiConfig.Gamepad current = TawamiConfigManager.get().gamepad;
            current.enabled = Boolean.FALSE.equals(current.enabled);
            TawamiConfigManager.save();
            rebuild();
        });
        y += ROW_STEP;

        float steerDeadzone = (float) (gamepad.steeringDeadzone == null ? 0.15 : gamepad.steeringDeadzone);
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT, 0.0f, 0.5f,
                Math.max(0.0f, Math.min(0.5f, steerDeadzone)), "Steering Deadzone", "%.2f", true, value -> {
            TawamiConfigManager.get().gamepad.steeringDeadzone = (double) value;
        }));
        y += ROW_STEP;

        float triggerDeadzone = (float) (gamepad.triggerDeadzone == null ? 0.05 : gamepad.triggerDeadzone);
        addDrawableChild(new ValueSlider(left, y, contentWidth, ROW_HEIGHT, 0.0f, 0.5f,
                Math.max(0.0f, Math.min(0.5f, triggerDeadzone)), "Trigger Deadzone", "%.2f", true, value -> {
            TawamiConfigManager.get().gamepad.triggerDeadzone = (double) value;
        }));
        y += ROW_STEP;

        addButton("Reset Deadzones", left, y, contentWidth, ROW_HEIGHT, true, () -> {
            TawamiConfigManager.get().gamepad.steeringDeadzone = 0.15;
            TawamiConfigManager.get().gamepad.triggerDeadzone = 0.05;
            setStatus("Gamepad deadzones reset", false);
            rebuild();
        });
    }

    @Override
    public void render(DrawContext context, int mouseX, int mouseY, float delta) {
        super.render(context, mouseX, mouseY, delta);
        context.drawCenteredTextWithShadow(textRenderer, this.title, this.width / 2, top, TEXT);

        if (page == Page.VEHICLE || page == Page.LIGHTS) {
            SoftBodyVehicle vehicle = targetVehicle();
            String label;
            if (vehicle == null) {
                label = "No vehicle nearby - enter a vehicle or stand within 16 blocks";
            } else {
                boolean controlled = client != null
                        && VehicleInputHandler.findControlledVehicle(client) == vehicle;
                label = "Target: Vehicle #" + vehicle.vehicleId + (controlled ? " (driving)" : " (nearby)");
            }
            context.drawCenteredTextWithShadow(textRenderer, Text.literal(label),
                    this.width / 2, top + 32, MUTED);
        }

        if (page == Page.VEHICLE) {
            context.drawCenteredTextWithShadow(textRenderer,
                    Text.literal("Collision softness: 1.0x = BeamNG-authored beams, higher = softer crumple"),
                    this.width / 2, statusY - 12, MUTED);
        } else if (page == Page.SETTINGS) {
            context.drawCenteredTextWithShadow(textRenderer,
                    Text.literal("Settings save to config/tawami.json when this screen closes"),
                    this.width / 2, statusY - 12, MUTED);
        } else if (page == Page.DEBUG) {
            context.drawCenteredTextWithShadow(textRenderer,
                    Text.literal("Debug commands /tawami debug ... are also still available"),
                    this.width / 2, statusY - 12, MUTED);
        }

        if (!status.isEmpty()) {
            context.drawCenteredTextWithShadow(textRenderer, Text.literal(status),
                    this.width / 2, statusY, statusError ? ERROR : OK);
        }
    }

    private ButtonWidget addButton(String label, int x, int y, int width, int height,
                                   boolean enabled, Runnable action) {
        ButtonWidget button = ButtonWidget.builder(Text.literal(label), ignored -> action.run())
                .dimensions(x, y, width, height).build();
        button.active = enabled;
        addDrawableChild(button);
        return button;
    }

    private SoftBodyVehicle targetVehicle() {
        if (client == null) return null;
        SoftBodyVehicle controlled = VehicleInputHandler.findControlledVehicle(client);
        if (controlled != null) return controlled;
        return client.player == null ? null : ClientVehicleManager.nearestVehicle(client.player, 16.0);
    }

    private String selectedVehicleName() {
        List<String> vehicles = catalog.vehicleNames();
        if (vehicles.isEmpty()) return "";
        vehicleIndex = Math.floorMod(vehicleIndex, vehicles.size());
        return vehicles.get(vehicleIndex);
    }

    private String selectedPcFile(List<String> pcs) {
        if (pcs.isEmpty()) return "";
        pcIndex = Math.floorMod(pcIndex, pcs.size());
        return pcs.get(pcIndex);
    }

    private String selectedColorName() {
        if (colorNames.isEmpty()) return "white";
        colorIndex = Math.floorMod(colorIndex, colorNames.size());
        return colorNames.get(colorIndex);
    }

    private void cycleVehicle(int delta) {
        List<String> vehicles = catalog.vehicleNames();
        if (vehicles.isEmpty()) return;
        vehicleIndex = Math.floorMod(vehicleIndex + delta, vehicles.size());
        pcIndex = 0;
        status = "";
        rebuild();
    }

    private void cyclePc(List<String> pcs, int delta) {
        if (pcs.isEmpty()) return;
        pcIndex = Math.floorMod(pcIndex + delta, pcs.size());
        rebuild();
    }

    private void cycleColor(int delta) {
        if (colorNames.isEmpty()) return;
        colorIndex = Math.floorMod(colorIndex + delta, colorNames.size());
        rebuild();
    }

    private void spawnVehicle(String vehicleName, String pcName) {
        if (!ClientPlayNetworking.canSend(VehicleSpawnPayload.ID)) {
            setStatus("The server does not support Tawami vehicle spawning", true);
            rebuild();
            return;
        }
        String rawColor = hexInput.trim().isEmpty() ? selectedColorName() : hexInput.trim();
        String canonicalColor = VehiclePaintColor.canonical(rawColor);
        if (canonicalColor == null) {
            setStatus("Invalid paint color '" + rawColor + "'. Use a color name or #RRGGBB.", true);
            rebuild();
            return;
        }
        ClientPlayNetworking.send(new VehicleSpawnPayload(vehicleName, pcName, canonicalColor));
        setStatus("Spawn requested: " + vehicleName, false);
        close();
    }

    private boolean isSportMode(SoftBodyVehicle vehicle) {
        double value = vehicle.electrics.get(ElectricSignals.SHIFT_MODE);
        return value == 0 ? vehicle.powertrain.defaultSportMode() : value > 0;
    }

    private String assistLabel(SoftBodyVehicle vehicle, String signal, String name) {
        if (vehicle == null) return name + ": -";
        double value = vehicle.electrics.get(signal);
        String state = value > 0 ? "ON" : value < 0 ? "OFF" : "AUTO";
        return name + ": " + state;
    }

    private void toggleAssist(String signal, String name) {
        SoftBodyVehicle target = targetVehicle();
        if (target == null) return;
        boolean enable = target.electrics.get(signal) < 0;
        VehicleInputHandler.setShiftPreference(target.electrics, signal, enable);
        setStatus(name + (enable ? " enabled" : " disabled"), false);
        rebuild();
    }

    private void applyTuningPreset(float scale) {
        float clamped = Math.max(SoftBodyVehicle.COLLISION_SOFTNESS_MIN,
                Math.min(SoftBodyVehicle.COLLISION_SOFTNESS_MAX, scale));
        TawamiConfigManager.get().collision.softness = clamped;
        SoftBodyVehicle target = targetVehicle();
        if (target != null) target.setCollisionSoftness(clamped);
        setStatus(String.format(Locale.ROOT, "Collision softness: %.2fx", clamped), false);
        rebuild();
    }

    private static String headlightLabel(VehicleLighting lighting) {
        if (lighting == null) return "OFF";
        return switch (lighting.headlightMode()) {
            case VehicleLighting.HEADLIGHTS_LOW -> "LOW";
            case VehicleLighting.HEADLIGHTS_HIGH -> "HIGH";
            default -> "OFF";
        };
    }

    private static String onOff(boolean value) {
        return value ? "ON" : "OFF";
    }

    private void setStatus(String message, boolean error) {
        status = message == null ? "" : message;
        statusError = error;
    }

    /** Slider mapped to a floating-point range with a formatted value label. */
    private static final class ValueSlider extends SliderWidget {
        private final float min;
        private final float max;
        private final String label;
        private final String format;
        private final boolean fixedDecimals;
        private final Consumer<Float> applier;

        ValueSlider(int x, int y, int width, int height, float min, float max, float initial,
                    String label, String format, boolean fixedDecimals, Consumer<Float> applier) {
            super(x, y, width, height, Text.empty(), normalized(initial, min, max));
            this.min = min;
            this.max = max;
            this.label = label;
            this.format = format;
            this.fixedDecimals = fixedDecimals;
            this.applier = applier;
            updateMessage();
        }

        private static double normalized(float value, float min, float max) {
            if (!(max > min)) return 0.0;
            return Math.max(0.0, Math.min(1.0, (value - min) / (max - min)));
        }

        private float currentValue() {
            return (float) (min + value * (max - min));
        }

        @Override
        protected void updateMessage() {
            String number = format.contains("f")
                    ? String.format(Locale.ROOT, format, currentValue())
                    : String.format(Locale.ROOT, format, currentValue());
            setMessage(Text.literal(label + ": " + number));
        }

        @Override
        protected void applyValue() {
            applier.accept(currentValue());
        }
    }
}
