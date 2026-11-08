// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.*;
import me.mzy.tawami.assets.material.RelaxedJson;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Assumptions;

import java.nio.charset.StandardCharsets;
import java.nio.file.*;
import java.security.MessageDigest;
import java.util.*;
import java.util.zip.ZipFile;

import static org.junit.jupiter.api.Assertions.*;

/** Opt-in, two exact compatible-data entries only; no simulation or implementation reads. */
class SbrRedlineInputDiagnosticTest {
    private static final Set<String> FIELDS=Set.of("inertia","friction","dynamicFriction","idleRPM","maxRPM",
            "revLimiterRPM","revLimiterType","revLimiterCutTime","torque","torqueModIntake","torqueModExhaust",
            "torqueModMult","turbocharger","frictionCoef","backPressureCoef","maxExhaustPower",
            "pressurePSI","engineDef","wastegateStart","wastegateLimit","pressureRatePSI");

    @Test void inspectOnlySelectedEngineDataFromTheLoggedSbrDctConfiguration() throws Exception {
        String dir=System.getProperty("tawami.sbrDiagnosticDir");
        Assumptions.assumeTrue(dir!=null,"opt-in local compatible-data diagnostic");
        Path out=Path.of(dir);
        JsonObject plan=JsonParser.parseString(Files.readString(out.resolve("plan.json"))).getAsJsonObject();
        JsonObject input=plan.getAsJsonObject("asset_read");
        JsonObject receipt=new JsonObject(),hashes=new JsonObject();
        JsonObject pc,parts;
        try(ZipFile zip=new ZipFile(input.get("archive").getAsString())) {
            List<JsonObject> parsed=new ArrayList<>();
            for(String field:List.of("pc","engine")) {
                String entry=input.get(field).getAsString();
                var member=zip.getEntry(entry);assertNotNull(member,"Exact allowed entry exists: "+entry);
                byte[] bytes;
                try(var stream=zip.getInputStream(member)){bytes=stream.readAllBytes();}
                hashes.addProperty(entry,HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(bytes)));
                parsed.add(JsonParser.parseString(RelaxedJson.clean(new String(bytes,StandardCharsets.UTF_8))).getAsJsonObject());
            }
            pc=parsed.get(0);parts=parsed.get(1);
        }
        receipt.add("entry_hashes",hashes);
        JsonObject selected=pc.getAsJsonObject("parts");assertNotNull(selected);
        Set<String> names=new LinkedHashSet<>();
        for(var e:selected.entrySet())if(e.getValue().isJsonPrimitive()&&e.getValue().getAsJsonPrimitive().isString())names.add(e.getValue().getAsString());
        JsonObject projected=new JsonObject();
        for(String name:names) {
            JsonElement value=parts.get(name);if(value==null||!value.isJsonObject())continue;
            JsonObject part=value.getAsJsonObject(),fields=new JsonObject();
            for(var entry:part.entrySet())if(entry.getValue().isJsonObject()) {
                JsonObject kept=new JsonObject();
                for(var v:entry.getValue().getAsJsonObject().entrySet()) {
                    String key=v.getKey(),plain=key;
                    if(key.length()>2&&key.charAt(0)=='$')plain=key.substring(2);
                    if(FIELDS.contains(plain))kept.add(key,v.getValue().deepCopy());
                }
                if(!kept.isEmpty())fields.add(entry.getKey(),kept);
            }
            if(!fields.isEmpty())projected.add(name,fields);
        }
        assertFalse(projected.isEmpty(),"Selected engine numeric projection exists");
        receipt.add("selected_part_projections",projected);
        receipt.addProperty("scope","Author-selected PC entries found in this engine JBeam only; not a live assembled-state export. Defaults, other files and override asset roots not read.");
        receipt.addProperty("entries_read",2);
        Files.writeString(out.resolve("input-projection.json"),new GsonBuilder().setPrettyPrinting().create().toJson(receipt)+"\n",StandardCharsets.UTF_8,StandardOpenOption.CREATE_NEW);
    }
}
