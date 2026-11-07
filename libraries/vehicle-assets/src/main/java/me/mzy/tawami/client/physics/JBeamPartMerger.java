/*
 * SPDX-License-Identifier: GPL-3.0-only
 * Copyright (c) 2026 M1AO
 *
 * Full replacement based on public documentation, original final-output game
 * observations and project interfaces. See LICENSE for the project GPL-3.0-only terms.
 * The previous implementation's adaptation history remains in SOURCE_PROVENANCE.md;
 * docs/designs/jbeam-part-merge.md records this replacement's evidence boundary.
 */
package me.mzy.tawami.client.physics;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonPrimitive;

import java.util.List;
import java.util.Map;
import java.util.Objects;

/** Builds an owned configuration view from parts in the assembler's chosen order. */
public final class JBeamPartMerger {
    private JBeamPartMerger() {}

    public static JsonObject mergeParts(List<JsonObject> parts) {
        JsonObject combined = new JsonObject();
        for (JsonObject part : parts) {
            mergePartInto(combined, part);
        }
        return combined;
    }

    public static void mergePartInto(JsonObject vehicleData, JsonObject part) {
        Objects.requireNonNull(vehicleData, "vehicleData");
        Objects.requireNonNull(part, "part");
        // Snapshot also makes merging an object into itself well-defined.
        JsonObject incoming = copy(part).getAsJsonObject();
        for (Map.Entry<String, JsonElement> section : incoming.entrySet()) {
            String name = section.getKey();
            JsonElement value = section.getValue();
            JsonElement previous = vehicleData.get(name);
            if (name.equals("components")) {
                vehicleData.add(name, combineComponents(previous, value));
            } else if (previous != null && previous.isJsonObject() && value.isJsonObject()) {
                overlayDictionary(previous.getAsJsonObject(), value.getAsJsonObject());
            } else if (previous != null && previous.isJsonArray() && value.isJsonArray()) {
                append(previous.getAsJsonArray(), value.getAsJsonArray(), 1);
            } else {
                vehicleData.add(name, value);
            }
        }
    }

    /** Ordinary dictionary members are values, not recursive merge requests. */
    private static void overlayDictionary(JsonObject target, JsonObject incoming) {
        for (Map.Entry<String, JsonElement> member : incoming.entrySet()) {
            String key = member.getKey();
            JsonElement value = member.getValue();
            if (key.length() > 2 && key.charAt(0) == '$' && numeric(value)) {
                char operation = key.charAt(1);
                // A retained modifier is itself an accumulator. Only when that
                // exact key is absent/non-numeric does the ordinary target apply.
                String destination = numeric(target.get(key)) ? key : key.substring(2);
                JsonElement base = target.get(destination);
                if (numeric(base) && (operation == '+' || operation == '*'
                        || operation == '<' || operation == '>')) {
                    double left = base.getAsDouble();
                    double right = value.getAsDouble();
                    double result = switch (operation) {
                        case '+' -> left + right;
                        case '*' -> left * right;
                        case '<' -> Math.min(left, right);
                        case '>' -> Math.max(left, right);
                        default -> throw new AssertionError(operation);
                    };
                    target.addProperty(destination, result);
                    continue;
                }
            }
            target.add(key, value);
        }
    }

    /** Components are generic recursive stores; even array headers are data here. */
    private static JsonElement combineComponents(JsonElement previous, JsonElement incoming) {
        if (previous != null && previous.isJsonObject() && incoming.isJsonObject()) {
            JsonObject target = previous.getAsJsonObject();
            for (Map.Entry<String, JsonElement> member : incoming.getAsJsonObject().entrySet()) {
                target.add(member.getKey(), combineComponents(target.get(member.getKey()), member.getValue()));
            }
            return target;
        }
        if (previous != null && previous.isJsonArray() && incoming.isJsonArray()) {
            append(previous.getAsJsonArray(), incoming.getAsJsonArray(), 0);
            return previous;
        }
        return incoming;
    }

    private static void append(JsonArray destination, JsonArray incoming, int start) {
        for (int index = start; index < incoming.size(); index++) {
            destination.add(incoming.get(index));
        }
    }

    private static boolean numeric(JsonElement element) {
        return element instanceof JsonPrimitive primitive && primitive.isNumber();
    }

    /** Gson retains explicit null object members; the observed JBeam data does not. */
    private static JsonElement copy(JsonElement value) {
        if (value.isJsonObject()) {
            JsonObject result = new JsonObject();
            for (Map.Entry<String, JsonElement> member : value.getAsJsonObject().entrySet()) {
                if (!member.getValue().isJsonNull()) {
                    result.add(member.getKey(), copy(member.getValue()));
                }
            }
            return result;
        }
        if (value.isJsonArray()) {
            JsonArray result = new JsonArray();
            for (JsonElement item : value.getAsJsonArray()) {
                result.add(copy(item));
            }
            return result;
        }
        return value.deepCopy();
    }
}
