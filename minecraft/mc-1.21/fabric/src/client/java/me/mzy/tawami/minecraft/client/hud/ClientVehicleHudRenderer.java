package me.mzy.tawami.minecraft.client.hud;

import me.mzy.tawami.assets.config.TawamiConfig;
import me.mzy.tawami.minecraft.client.ClientVehicleManager;
import me.mzy.tawami.minecraft.client.config.TawamiConfigManager;
import me.mzy.tawami.minecraft.client.input.SeatAdjustController;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.lights.VehicleLighting;
import net.fabricmc.fabric.api.client.rendering.v1.HudRenderCallback;
import net.minecraft.client.MinecraftClient;
import net.minecraft.client.gui.DrawContext;
import net.minecraft.text.Text;

import java.util.Locale;

/** Minimal powertrain HUD for the Tawami vehicle the local player is riding. */
public final class ClientVehicleHudRenderer {
    private record HudState(int vehicleId, float engineRpm, float maxRpm, float speedKmh, String gear, String shiftMode,
                            float turboPressurePsi, float superchargerPressurePsi,
                            String lightsText, boolean electric, float batterySoc,
                            float batteryChargeKWh, float batteryCapacityKWh, boolean handbrake,
                            boolean absEquipped, boolean absActive, int launchControlPhase) {}

    private static volatile HudState state;
    private static double physicsTotalMs;

    private ClientVehicleHudRenderer() {}

    /** Called at the client tick barrier, after the previous physics worker has joined. */
    public static void publish(MinecraftClient client, double totalMs) {
        physicsTotalMs = totalMs;
        if (client.player == null || client.player.getVehicle() == null) {
            state = null;
            return;
        }
        int vehicleId = client.player.getVehicle().getId();
        SoftBodyVehicle vehicle = ClientVehicleManager.getVehicle(vehicleId);
        if (vehicle == null) {
            state = null;
            return;
        }
        boolean electric = vehicle.powertrain.isElectricDrive();
        double speedMps = Double.isFinite(vehicle.horizontalSpeedMps())
                ? vehicle.horizontalSpeedMps() : vehicle.bodySpeedMps;
        float speedKmh = (float) Math.max(0.0, speedMps * 3.6);
        boolean handbrake = vehicle.electrics.get(ElectricSignals.PARKING_BRAKE_INPUT) > 0.05;
        boolean absEquipped = vehicle.wheels.hasAbs();
        boolean absActive = vehicle.wheels.isAbsActive();
        state = new HudState(vehicleId,
                vehicle.powertrain.debugEngineRPM(),
                vehicle.powertrain.debugMaxRPM(),
                speedKmh,
                vehicle.powertrain.debugCurrentGearName(),
                vehicle.powertrain.drivingShiftDisplay(),
                vehicle.powertrain.debugTurboPressurePSI(),
                vehicle.powertrain.debugSuperchargerPressurePSI(),
                lightsText(vehicle.lighting),
                electric,
                electric ? vehicle.powertrain.debugBatterySOC() : Float.NaN,
                electric ? vehicle.powertrain.debugBatteryChargeKWh() : Float.NaN,
                electric ? vehicle.powertrain.debugBatteryCapacityKWh() : Float.NaN,
                handbrake, absEquipped, absActive, vehicle.powertrain.debugLaunchControlPhase());
    }

    private static String lightsText(VehicleLighting lighting) {
        StringBuilder text = new StringBuilder();
        switch (lighting.headlightMode()) {
            case VehicleLighting.HEADLIGHTS_LOW:
                text.append("LOW");
                break;
            case VehicleLighting.HEADLIGHTS_HIGH:
                text.append("HIGH");
                break;
            default:
                text.append("OFF");
        }
        switch (lighting.indicator()) {
            case VehicleLighting.INDICATOR_LEFT:
                text.append(" + L*");
                break;
            case VehicleLighting.INDICATOR_RIGHT:
                text.append(" + R*");
                break;
            case VehicleLighting.INDICATOR_HAZARD:
                text.append(" + HAZ*");
                break;
            default:
                break;
        }
        if (lighting.isBrakeLightsOn()) {
            text.append(" + BRAKE");
        }
        if (lighting.isReverseLightOn()) {
            text.append(" + REV");
        }
        if (lighting.isFogOn()) {
            text.append(" + FOG");
        }
        return text.toString();
    }

    public static void register() {
        HudRenderCallback.EVENT.register((drawContext, tickCounter) -> {
            MinecraftClient client = MinecraftClient.getInstance();
            HudState snapshot = state;
            if (client.options.hudHidden || client.player == null || client.world == null) return;
            drawContext.drawTextWithShadow(client.textRenderer,
                    Text.literal(String.format("Physics total: %.2f ms", physicsTotalMs)), 10, 10, 0xFFFFFF);
            if (snapshot == null
                    || client.player.getVehicle() == null
                    || client.player.getVehicle().getId() != snapshot.vehicleId()) return;

            drawSpeedometer(drawContext, client, snapshot);

            if (snapshot.electric()) {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format(Locale.ROOT, "Motor RPM: %.0f", snapshot.engineRpm())), 10, 20, 0xFFFFFF);
            } else {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format("Engine RPM: %.0f", snapshot.engineRpm())), 10, 20, 0xFFFFFF);
            }
            drawContext.drawTextWithShadow(client.textRenderer,
                    Text.literal("Gear: " + snapshot.gear() + (snapshot.shiftMode().isEmpty() ? "" : "  " + snapshot.shiftMode())), 10, 30, 0xFFFFFF);
            if (snapshot.electric()) {
                int batteryPercent = Float.isFinite(snapshot.batterySoc())
                        ? (int) Math.round(Math.max(0f, Math.min(1f, snapshot.batterySoc())) * 100.0f) : 0;
                String battery = Float.isFinite(snapshot.batteryChargeKWh()) && Float.isFinite(snapshot.batteryCapacityKWh())
                        ? String.format(Locale.ROOT, "Battery: %d%% (%.1f / %.1f kWh)", batteryPercent,
                                snapshot.batteryChargeKWh(), snapshot.batteryCapacityKWh())
                        : String.format(Locale.ROOT, "Battery: %d%%", batteryPercent);
                drawContext.drawTextWithShadow(client.textRenderer, Text.literal(battery), 10, 40, 0xFFFFFF);
                int barX = 10;
                int barY = 52;
                int barWidth = 100;
                int barHeight = 5;
                drawContext.fill(barX, barY, barX + barWidth, barY + barHeight, 0x66000000);
                int filled = Math.round(barWidth * (batteryPercent / 100.0f));
                int barColor = batteryPercent < 15 ? 0xFFE53935 : 0xFF4CAF50;
                drawContext.fill(barX, barY, barX + filled, barY + barHeight, barColor);
            } else {
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format("Turbo pressure proxy: %.2f PSI", snapshot.turboPressurePsi())), 10, 40, 0xFFFFFF);
                drawContext.drawTextWithShadow(client.textRenderer,
                        Text.literal(String.format("Supercharger pressure proxy: %.2f PSI", snapshot.superchargerPressurePsi())), 10, 50, 0xFFFFFF);
            }
            drawContext.drawTextWithShadow(client.textRenderer,
                    Text.literal("Lights: " + snapshot.lightsText()), 10, snapshot.electric() ? 62 : 60, 0xFFFFFF);

            if (SeatAdjustController.isAdjusting(client)) {
                boolean chinese = client.options.language != null
                        && client.options.language.toLowerCase(Locale.ROOT).startsWith("zh");
                int hintY = snapshot.electric() ? 76 : 74;
                SoftBodyVehicle ridden = ClientVehicleManager.getVehicle(snapshot.vehicleId());
                TawamiConfig.SeatOffset offset = SeatAdjustController.offsetFor(ridden);
                drawContext.drawTextWithShadow(client.textRenderer, Text.literal(chinese
                                ? "座椅调整中  W/S 前后  A/D 左右  PgUp/PgDn 上下  Shift 精细  F9 完成"
                                : "Seat adjust  W/S fwd/back  A/D left/right  PgUp/PgDn up/down  Shift fine  F9 done"),
                        10, hintY, 0xFFFFE066);
                drawContext.drawTextWithShadow(client.textRenderer, Text.literal(String.format(Locale.ROOT,
                                "%s  F %+.3f  L %+.3f  U %+.3f",
                                SeatAdjustController.seriesOf(ridden), offset.forward, offset.left, offset.up)),
                        10, hintY + 10, 0xFFFFE066);
            }
        });
    }

    /** Reference-style circular tachometer/speedometer with configurable position and size. */
    private static void drawSpeedometer(DrawContext context, MinecraftClient client, HudState snapshot) {
        TawamiConfig.Hud hud = TawamiConfigManager.get().hud;
        if (hud == null || !hud.speedometer) return;
        int screenW = context.getScaledWindowWidth();
        int screenH = context.getScaledWindowHeight();
        float scale = (float) Math.max(0.6, Math.min(2.5, hud.speedometerScale));
        int radius = Math.round(56.0f * scale);
        int margin = 4;
        int minX = radius + margin, maxX = screenW - radius - margin;
        int minY = radius + margin, maxY = screenH - radius - margin;
        int cx;
        if (maxX < minX) {
            cx = screenW / 2;
        } else {
            cx = (int) Math.round(screenW * hud.speedometerX);
            cx = Math.max(minX, Math.min(maxX, cx));
        }
        int cy;
        if (maxY < minY) {
            cy = screenH / 2;
        } else {
            cy = (int) Math.round(screenH * hud.speedometerY);
            cy = Math.max(minY, Math.min(maxY, cy));
        }

        var matrices = context.getMatrices();
        matrices.push();
        matrices.translate(cx, cy, 0.0f);
        matrices.scale(scale, scale, 1.0f);
        drawGauge(context, client, snapshot, 0, 0);
        matrices.pop();
    }

    private static void drawGauge(DrawContext context, MinecraftClient client, HudState snapshot, int cx, int cy) {
        final int radius = 56;
        fillCircle(context, cx, cy, radius, 0xB80A0C10);
        fillCircle(context, cx, cy, radius - 2, 0xB812151B);

        float maxRpm = Float.isFinite(snapshot.maxRpm()) && snapshot.maxRpm() > 0.0f
                ? snapshot.maxRpm() : 8000.0f;
        int maxTicks = Math.max(6, Math.min(12, (int) Math.ceil(maxRpm / 1000.0f)));
        double redlineFraction = 0.88;

        for (int i = 0; i <= maxTicks; i++) {
            double frac = i / (double) maxTicks;
            double angle = Math.toRadians(135.0 + frac * 270.0);
            double c = Math.cos(angle), s = Math.sin(angle);
            boolean red = frac >= redlineFraction;
            int tickColor = red ? 0xFFFF3B5C : 0xFFD3D8E0;
            drawLine(context, cx + c * 52.0, cy + s * 52.0, cx + c * 44.0, cy + s * 44.0, tickColor, 2);
            int labelX = (int) Math.round(cx + c * 36.0);
            int labelY = (int) Math.round(cy + s * 36.0);
            context.drawCenteredTextWithShadow(client.textRenderer, Text.literal(Integer.toString(i)),
                    labelX, labelY - 4, red ? 0xFFFF6B84 : 0xFFCDD3DD);
            if (i < maxTicks) {
                double midAngle = Math.toRadians(135.0 + (i + 0.5) * 270.0 / maxTicks);
                double mc = Math.cos(midAngle), ms = Math.sin(midAngle);
                drawLine(context, cx + mc * 50.0, cy + ms * 50.0, cx + mc * 46.0, cy + ms * 46.0,
                        0x88979EAA, 1);
            }
        }

        float rpmNorm = Math.max(0.0f, Math.min(1.0f, snapshot.engineRpm() / (maxTicks * 1000.0f)));
        double needleAngle = Math.toRadians(135.0 + rpmNorm * 270.0);
        double nc = Math.cos(needleAngle), ns = Math.sin(needleAngle);
        drawLine(context, cx + nc * 2.0, cy + ns * 2.0, cx + nc * 40.0, cy + ns * 40.0, 0xFFFFFFFF, 2);

        fillCircle(context, cx, cy - 1, 15, 0xFFD8DEE8);
        fillCircle(context, cx, cy - 1, 13, 0xFF0C0F15);
        String gear = snapshot.gear() == null || snapshot.gear().isBlank() ? "N" : snapshot.gear();
        int gearColor = "R".equalsIgnoreCase(gear) ? 0xFFFF6B6B : 0xFFFFFFFF;
        drawScaledCenteredText(context, client, gear, cx, cy - 6, 1.15f, gearColor);

        int lampY = cy - 29;
        String lc = "LC";
        String tcr = "TCR";
        String abs = "ABS";
        int gap = 8;
        int lcWidth = client.textRenderer.getWidth(lc);
        int tcrWidth = client.textRenderer.getWidth(tcr);
        int absWidth = client.textRenderer.getWidth(abs);
        int lampX = cx - 8 - (lcWidth + gap + tcrWidth + gap + absWidth) / 2;
        // LC lamp: grey on standby, amber while holding launch RPM, red while launching.
        int lcColor = snapshot.launchControlPhase() == 1 ? 0xFFFFB020
                : (snapshot.launchControlPhase() == 2 ? 0xFFFF4040 : 0x887E8899);
        context.drawTextWithShadow(client.textRenderer, Text.literal(lc), lampX, lampY, lcColor);
        lampX += lcWidth + gap;
        context.drawTextWithShadow(client.textRenderer, Text.literal(tcr), lampX, lampY, 0x887E8899);
        lampX += tcrWidth + gap;
        // ABS lamp: dark when the vehicle has no ABS, grey on standby, amber/red while regulating.
        int absColor = snapshot.absActive() ? 0xFFFFB020
                : (snapshot.absEquipped() ? 0xFF9AA6B8 : 0x557E8899);
        context.drawTextWithShadow(client.textRenderer, Text.literal(abs), lampX, lampY, absColor);
        context.drawCenteredTextWithShadow(client.textRenderer, Text.literal("(P)"),
                cx + 33, cy - 29, snapshot.handbrake() ? 0xFFFF4040 : 0x557E8899);

        context.drawCenteredTextWithShadow(client.textRenderer, Text.literal("KM/H"),
                cx, cy + 15, 0xFF9AA6B8);
        int speed = Math.max(0, Math.round(snapshot.speedKmh()));
        drawScaledCenteredText(context, client, Integer.toString(speed), cx, cy + 26, 2.0f, 0xFFFFFFFF);
    }

    private static void drawScaledCenteredText(DrawContext context, MinecraftClient client, String text,
                                               int centerX, int topY, float scale, int color) {
        var matrices = context.getMatrices();
        matrices.push();
        matrices.translate(centerX, topY, 0.0f);
        matrices.scale(scale, scale, 1.0f);
        context.drawCenteredTextWithShadow(client.textRenderer, Text.literal(text), 0, 0, color);
        matrices.pop();
    }

    private static void fillCircle(DrawContext context, int cx, int cy, int radius, int color) {
        int r2 = radius * radius;
        for (int dy = -radius; dy <= radius; dy++) {
            int dx = (int) Math.sqrt(Math.max(0, r2 - dy * dy));
            context.fill(cx - dx, cy + dy, cx + dx + 1, cy + dy + 1, color);
        }
    }

    private static void drawLine(DrawContext context, double x0, double y0, double x1, double y1,
                                 int color, int thickness) {
        double dx = x1 - x0, dy = y1 - y0;
        int steps = Math.max(1, (int) Math.ceil(Math.max(Math.abs(dx), Math.abs(dy))));
        for (int i = 0; i <= steps; i++) {
            double t = i / (double) steps;
            int x = (int) Math.round(x0 + dx * t);
            int y = (int) Math.round(y0 + dy * t);
            context.fill(x, y, x + thickness, y + thickness, color);
        }
    }
}
