// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.*;
import me.mzy.tawami.assets.material.RelaxedJson;
import org.junit.jupiter.api.Assumptions;
import org.junit.jupiter.api.Test;
import java.nio.file.*;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.util.*;
import java.util.zip.ZipFile;
import static org.junit.jupiter.api.Assertions.*;

class LimiterSelectionDataTest {
    @Test void selectedEcuDataOverridesBaseLimiterDeclaration() throws Exception {
        String corpus=System.getProperty("tawami.limiterSelectionCorpus");
        if(corpus==null||corpus.isBlank())corpus=System.getenv("TAWAMI_JBEAM_CORPUS");
        Assumptions.assumeTrue(corpus!=null&&!corpus.isBlank(),
                "set tawami.limiterSelectionCorpus or TAWAMI_JBEAM_CORPUS to opt into local compatible data");
        Path corpusRoot=Path.of(corpus),archive=corpusRoot.resolve("sbr.zip");
        Assumptions.assumeTrue(Files.isRegularFile(archive),"optional local data must contain sbr.zip");
        String output=System.getProperty("tawami.limiterSelectionEvidenceDir");
        Assumptions.assumeTrue(output!=null&&!output.isBlank(),
                "set tawami.limiterSelectionEvidenceDir to choose the receipt output directory");
        Path out=Path.of(output);JsonObject receipt=new JsonObject(),hashes=new JsonObject();
        try(ZipFile zip=new ZipFile(archive.toFile())) {
            // The first frozen inspection proved PC omits ECU; follow only the
            // already-known selected base engine's explicit ECU default slot.
            String member="vehicles/sbr/sbr_engine.jbeam";
            JsonObject data=read(zip,member,hashes),base=data.getAsJsonObject("sbr_engine_2.0"),fields=new JsonObject();
            Set<String> ecuParts=new LinkedHashSet<>();
            JsonArray defaults=new JsonArray();
            for(String section:List.of("slots","slots2"))if(base.has(section)) {
                JsonArray rows=base.getAsJsonArray(section);int type=0,part=1;
                JsonArray header=rows.get(0).getAsJsonArray();
                for(int i=0;i<header.size();i++) {
                    if(header.get(i).getAsString().equals("type"))type=i;
                    if(header.get(i).getAsString().equals("default"))part=i;
                }
                for(int i=1;i<rows.size();i++)if(rows.get(i).isJsonArray()) {
                    JsonArray row=rows.get(i).getAsJsonArray();
                    if(row.size()>Math.max(type,part)&&row.get(type).isJsonPrimitive()
                            &&row.get(type).getAsString().toLowerCase(Locale.ROOT).contains("ecu")) {
                        ecuParts.add(row.get(part).getAsString());defaults.add(row.get(part));
                    }
                }
            }
            assertFalse(ecuParts.isEmpty(),"Engine declares a default ECU slot");
            receipt.add("default_ecu_parts",defaults);receipt.addProperty("member",member);
            for(String name:ecuParts)if(data.has(name)) {
                JsonObject engine=data.getAsJsonObject(name).getAsJsonObject("mainEngine");
                if(engine==null)continue;JsonObject kept=new JsonObject();
                for(String key:List.of("revLimiterType","revLimiterRPM","revLimiterCutTime","maxRPM"))
                    if(engine.has(key))kept.add(key,engine.get(key));
                fields.add(name,kept);
            }
            receipt.addProperty("resolved_in_allowed_entry",!fields.isEmpty());receipt.add("selected_ecu_limiter_fields",fields);
        }
        receipt.add("entry_hashes",hashes);receipt.addProperty("recovery_entry_reads",1);
        Files.writeString(out.resolve("ecu-selection.json"),new GsonBuilder().setPrettyPrinting().create().toJson(receipt)+"\n",StandardCharsets.UTF_8,StandardOpenOption.CREATE_NEW);
    }
    private static JsonObject read(ZipFile zip,String name,JsonObject hashes) throws Exception {
        var entry=zip.getEntry(name);assertNotNull(entry);byte[] bytes;
        try(var stream=zip.getInputStream(entry)){bytes=stream.readAllBytes();}
        hashes.addProperty(name,HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(bytes)));
        return JsonParser.parseString(RelaxedJson.clean(new String(bytes,StandardCharsets.UTF_8))).getAsJsonObject();
    }
}
