package me.mzy.tawami.assets.jbeam;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import me.mzy.tawami.simulation.physics.LatchTrigger;
import me.mzy.tawami.simulation.physics.NodeContainer;
import me.mzy.tawami.simulation.physics.PhysicsSpecs.Vec3;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.joml.Vector3d;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.regex.Pattern;

/** Imports the public legacy trigger tables and maps only direct latch toggles to Tawami. */
final class JBeamLatchTriggerParser {
    private static final Pattern DIRECT_TOGGLE = Pattern.compile(
            "controller\\.getControllerSafe\\(\\s*(['\"])([\\w.-]+)\\1\\s*\\)\\s*\\.toggleGroup\\(\\s*\\)\\s*;?");
    private static final float OPEN_SPEED = 3.0f;

    private JBeamLatchTriggerParser() {}

    static List<LatchTrigger> parse(List<JBeamAssembler.PartEntry> parts, SoftBodyVehicle vehicle) {
        Map<String, String> events = new HashMap<>();
        Map<String, String> links = new HashMap<>();
        for (var part : parts) {
            for (Row row : rows(part.json, "events")) {
                String event = row.string("id");
                if (event == null) continue;
                String command = row.option("onDown");
                if (command == null) command = row.option("onUp");
                if (command == null) continue;
                var match = DIRECT_TOGGLE.matcher(command);
                if (match.matches() && vehicle.couplers.hasLatchGroup(match.group(2))) {
                    events.put(event, match.group(2));
                } else {
                    events.remove(event);
                }
            }
            for (Row row : rows(part.json, "triggerEventLinks")) {
                String id = row.string("triggerid:triggers");
                String event = row.string("targeteventid:events");
                if (id != null && event != null && "action0".equals(row.string("action"))) {
                    links.put(id, event);
                }
            }
        }
        if (events.isEmpty() || links.isEmpty()) return List.of();

        NodeContainer nodes = vehicle.nodes;
        Vector3d center = new Vector3d();
        int finiteNodes = 0;
        for (int i = 0; i < nodes.count; i++) {
            Vector3d position = rest(nodes, i);
            if (position.isFinite()) {
                center.add(position);
                finiteNodes++;
            }
        }
        if (finiteNodes > 0) center.div(finiteNodes);

        Map<String, LatchTrigger> triggers = new LinkedHashMap<>();
        for (var part : parts) {
            for (Row row : rows(part.json, "triggers")) {
                String id = row.string("id");
                String group = events.get(links.get(id));
                if (id == null || group == null) continue;
                LatchTrigger trigger = trigger(row, part.variables, vehicle, group, center);
                if (trigger != null) triggers.put(id, trigger);
            }
        }
        return List.copyOf(triggers.values());
    }

    private static LatchTrigger trigger(Row row, Map<String, Double> variables, SoftBodyVehicle vehicle,
                                        String group, Vector3d center) {
        NodeContainer nodes = vehicle.nodes;
        Integer ref = nodes.nameToIndex.get(row.string("idref:"));
        Integer x = nodes.nameToIndex.get(row.string("idx:"));
        Integer y = nodes.nameToIndex.get(row.string("idy:"));
        if (ref == null || x == null || y == null || ref.equals(x) || ref.equals(y) || x.equals(y)) return null;
        if (row.cell("basetranslationglobal") != null || row.cell("basetranslationglobalelastic") != null
                || row.cell("basetranslationglobalrigid") != null) return null;

        String type = row.string("type");
        boolean sphere = "sphere".equals(type);
        JsonElement dimensions = row.cell("size");
        Vec3 size;
        if (sphere && dimensions != null && dimensions.isJsonPrimitive()) {
            Float radius = JBeamParser.evaluateBeamNGExpression(dimensions.getAsString(), variables);
            if (radius == null || !(radius > 0.0f) || !Float.isFinite(radius)) return null;
            size = new Vec3(radius, 0, 0);
        } else if ("box".equals(type)) {
            size = vector(dimensions, variables);
            if (size.equals(Vec3.ZERO)) return null;
        } else {
            return null;
        }

        Vec3 offset = vector(row.cell("basetranslation"), variables);
        Vec3 rotation = vector(row.cell("baserotation"), variables);
        Vector3d origin = rest(nodes, ref);
        Vector3d normal = rest(nodes, x).sub(origin).normalize()
                .cross(rest(nodes, y).sub(origin).normalize());
        if (!(normal.lengthSquared() > 1e-10)) return null;
        double outward = normal.dot(origin.sub(center)) >= 0 ? 1 : -1;
        var endpoints = vehicle.couplers.latchEndpointsForPart(group, nodes.partId[ref], nodes);
        var handle = endpoints == null
                ? new SoftBodyVehicle.LatchHandle(ref, 0, group, -1, 0)
                : new SoftBodyVehicle.LatchHandle(endpoints.flap(), 0, group, endpoints.body(), OPEN_SPEED);
        return new LatchTrigger(handle, ref, x, y, sphere, size, offset, rotation, outward);
    }

    private static Vector3d rest(NodeContainer nodes, int i) {
        return new Vector3d(nodes.baseX[i], nodes.baseY[i], nodes.baseZ[i]);
    }

    private static Vec3 vector(JsonElement element, Map<String, Double> variables) {
        if (element == null || !element.isJsonObject()) return Vec3.ZERO;
        JsonObject object = element.getAsJsonObject();
        float x = JBeamParser.getFloatSafe(object, "x", 0.0f, variables);
        float y = JBeamParser.getFloatSafe(object, "y", 0.0f, variables);
        float z = JBeamParser.getFloatSafe(object, "z", 0.0f, variables);
        return Float.isFinite(x) && Float.isFinite(y) && Float.isFinite(z) ? new Vec3(x, y, z) : Vec3.ZERO;
    }

    private static List<Row> rows(JsonObject part, String name) {
        JsonElement section = part.get(name);
        if (section == null || !section.isJsonArray()) return List.of();
        List<Row> rows = new ArrayList<>();
        Map<String, Integer> columns = new HashMap<>();
        boolean header = true;
        for (JsonElement element : section.getAsJsonArray()) {
            if (!element.isJsonArray()) continue;
            JsonArray cells = element.getAsJsonArray();
            if (header) {
                for (int i = 0; i < cells.size(); i++) {
                    String field = JBeamParser.getStringCell(cells.get(i));
                    if (field != null) columns.put(field.toLowerCase(Locale.ROOT), i);
                }
                header = false;
            } else {
                rows.add(new Row(columns, cells));
            }
        }
        return rows;
    }

    private record Row(Map<String, Integer> columns, JsonArray cells) {
        JsonElement cell(String key) {
            Integer index = columns.get(key);
            return index == null || index >= cells.size() ? null : cells.get(index);
        }

        String string(String key) {
            return JBeamParser.getStringCell(cell(key));
        }

        String option(String key) {
            for (int i = cells.size() - 1; i >= 0; i--) {
                JsonElement item = cells.get(i);
                if (!item.isJsonObject()) continue;
                String value = JBeamParser.getStringCell(item.getAsJsonObject().get(key));
                if (value != null) return value;
            }
            return string(key.toLowerCase(Locale.ROOT));
        }
    }
}
