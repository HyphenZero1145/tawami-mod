// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.client.physics.powertrain;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import java.nio.file.*;
import java.nio.charset.StandardCharsets;
import java.util.*;
import java.util.zip.*;
import static org.junit.jupiter.api.Assertions.*;

class PowertrainCsvIncludesTest {
    @TempDir Path root;
    private static final String PATH="vehicles/common/engines/test.csv";
    private static final String INCLUDE="$=include('"+PATH+"')";
    private static final byte[] CSV="\uFEFF\"rpm\",\"torque\"\r\n0,0\r\n1000,200\r\n6000,100\r\n".getBytes(StandardCharsets.UTF_8);
    private static Map<String,Object> part(String value){return Map.of("engine",Map.of("torque",value));}
    private static Object torque(List<Map<String,Object>> parts){return ((Map<?,?>)parts.getFirst().get("engine")).get("torque");}

    @Test void resolvesOnlyCompleteLiteralCallsWithoutChangingOriginalOrRepeatedReads() {
        var original=part(INCLUDE);int[] reads={0};
        var resolved=PowertrainCsvIncludes.resolve(List.of(original,original),path->{reads[0]++;assertEquals(PATH,path);return CSV;});
        assertEquals(1,reads[0]);assertEquals(INCLUDE,torque(List.of(original)));
        assertEquals(List.of(List.of("rpm","torque"),List.of(0.0,0.0),List.of(1000.0,200.0),List.of(6000.0,100.0)),torque(resolved));
        for(String expression:List.of(INCLUDE+"+1","$=include($path)","$=include('vehicles/common/a.xlsx','Sheet1')")) {
            var unchanged=PowertrainCsvIncludes.resolve(List.of(part(expression)),path->{fail("unsupported expression read");return CSV;});
            assertEquals(expression,torque(unchanged));
        }
    }
    @Test void rejectsUnsafePathsBeforeReadingAndPreservesFailedCoreInputs() {
        for(String path:List.of("vehicles/common/../a.csv","/vehicles/common/a.csv","vehicles/common//a.csv","vehicles/common/./a.csv","vehicles/common/a.lua","vehicles/common/C:a.csv","vehicles/common/a\\b.csv")) {
            String expr="$=include('"+path+"')";
            var result=PowertrainCsvIncludes.resolve(List.of(part(expr)),p->{fail("invalid path read");return CSV;});
            assertEquals(expr,torque(result));
        }
        var failed=PowertrainCsvIncludes.resolve(List.of(part(INCLUDE)),p->{throw new java.io.IOException("missing");});
        assertEquals(INCLUDE,torque(failed));
    }
    @Test void malformedCsvIsRejectedRatherThanTruncatedOrDefaulted() throws Exception {
        for(String text:List.of("rpm,torque\n0,1,2", "rpm,torque\n0,NaN", "rpm,torque\n0,Infinity", "rpm,torque\n0,", "rpm,torque\n\"0,1", "rpm,torque\n\"0\"oops,1", "rpm,torque"))
            assertThrows(java.io.IOException.class,()->PowertrainCsvIncludes.parse(text.getBytes(StandardCharsets.UTF_8)),text);
        assertThrows(java.io.IOException.class,()->PowertrainCsvIncludes.parse(new byte[1024*1024+1]));
        assertThrows(java.io.IOException.class,()->PowertrainCsvIncludes.parse(new byte[]{(byte)0xff}));
        assertEquals("a,b",PowertrainCsvIncludes.parse("\"a,b\",\"c\"\"d\"\n0,1".getBytes(StandardCharsets.UTF_8)).getFirst().getFirst());
    }
    @Test void readsConflictResolvedZipAndLooseAssetsUsingLogicalPaths() throws Exception {
        try(var zip=new ZipOutputStream(Files.newOutputStream(root.resolve("common.zip")))) {
            zip.putNextEntry(new ZipEntry("vehicles/common/engines/Test.csv"));zip.write(CSV);zip.closeEntry();
        }
        assertEquals(4,((List<?>)torque(PowertrainCsvIncludes.resolve(List.of(part(INCLUDE)),List.of(root.toFile())))).size());
        Path other=root.resolve("other");Files.createDirectories(other.resolve("mod/vehicles/demo"));
        Files.writeString(other.resolve("mod/vehicles/demo/curve.csv"),"rpm,torque\n0,0\n1000,90");
        assertEquals(List.of(1000.0,90.0),((List<?>)torque(PowertrainCsvIncludes.resolve(List.of(part("$=include(\"vehicles/demo/curve.csv\")")),List.of(other.toFile())))).getLast());
    }
    @Test void nitrousEquippedCsvEngineKeepsCompanionAndStarterAndStillRejectsMissingTorque() {
        var v=SplitPowertrainRuntimeTest.body();
        var graph=SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",100),false,1,1);
        var table=new ArrayList<Object>();table.add(List.of("type","name","inputName","inputIndex"));
        for(var d:graph)table.add(List.of(d.type(),d.name(),d.inputName(),d.inputIndex(),d.parameters()));
        var engine=Map.<String,Object>of("torque",INCLUDE,"inertia",1,"idleRPM",800,"maxRPM",6000,
                "nitrousOxideInjection","nitrous","supercharger","sc");
        var sc=Map.<String,Object>of("type","roots","gearRatio",1,"pressurePSIPer1kRPM",2,"pressureRatePSI",250,
                "clutchEngageRPM",0,"crankLossPer1kRPM",.04,"boostController",List.of(List.of(0,.2),List.of(100,1)));
        var original=Map.<String,Object>of("powertrain",table,"engine",engine,"sc",sc);
        var parts=PowertrainCsvIncludes.resolve(List.of(original),p->CSV);
        me.mzy.tawami.client.assets.PowertrainVehicleAssembler.assembleInto(v.powertrain,parts,Map.of());v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        assertTrue(v.powertrain.superchargerActive(0));
        assertTrue(v.powertrain.configurationDiagnostics().toString().contains("nitrous disabled"));
        v.powertrain.engineState(0).angularVelocity=0;v.powertrain.engineState(0).running=false;
        v.powertrain.setControls(0,0,true);
        for(int i=0;i<1000;i++)v.powertrain.solve(.0005f);
        assertTrue(v.powertrain.engineState(0).angularVelocity>0);
        assertTrue(v.powertrain.engineState(0).running);
        assertEquals(INCLUDE,engine.get("torque"));assertEquals("nitrous",engine.get("nitrousOxideInjection"));
        var bad=new LinkedHashMap<>(engine);bad.put("torque","$=include('vehicles/common/missing.csv')");
        v.powertrain.clear();me.mzy.tawami.client.assets.PowertrainVehicleAssembler.assembleInto(v.powertrain,List.of(Map.of("powertrain",table,"engine",bad)),Map.of());v.powertrain.finalizeSetup();
        assertEquals(0,v.powertrain.driveCount());
    }
}
