// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.JsonObject;
import me.mzy.tawami.simulation.physics.*;
import me.mzy.tawami.assets.jbeam.*;
import me.mzy.tawami.simulation.physics.*;
import org.junit.jupiter.api.Test;
import java.nio.file.*;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/** Optional local asset integration. No game process, source implementation or asset copies. */
class DragPowertrainCompatibilityTest {
    @Test void bluebuckDragStarts() { check("bluebuck"); }
    @Test void burnsideDragStarts() { check("burnside"); }
    @Test void hopperDragStarts() { check("hopper"); }
    @Test void scintillaDragStarts() { check("scintilla"); }

    private static void check(String name) {
        String location=System.getenv("TAWAMI_TEST_VEHICLES");
        assumeTrue(location!=null&&Files.isDirectory(Path.of(location)),"set TAWAMI_TEST_VEHICLES to locally owned vehicle assets");
        var roots=List.of(Path.of(location).toFile());
        var registry=new LinkedHashMap<String,JsonObject>();var config=new LinkedHashMap<String,String>();
        assertTrue(JBeamLoader.loadVehicle(roots,name,"drag.pc",registry,config));
        // Decorative props can log via the Fabric mod initializer, which requires a
        // bootstrapped Minecraft registry. Keep all physical/selection/powertrain data;
        // omit only that rendering section in this headless integration fixture.
        registry.values().forEach(part->part.remove("props"));
        var v=new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(roots).assembleVehicle(name,config,registry,v),name);
        assertEquals(1,v.powertrain.driveCount(),name+v.powertrain.configurationDiagnostics());
        assertTrue(v.powertrain.configurationDiagnostics().toString().contains("nitrous disabled"));
        if(!name.equals("scintilla"))assertTrue(v.powertrain.superchargerActive(0),name+v.powertrain.configurationDiagnostics());
        else assertTrue(v.powertrain.turboObservationActive(0),v.powertrain.turboObservationDiagnostic(0));
        var engine=v.powertrain.engineState(0);engine.angularVelocity=0;engine.running=false;
        v.powertrain.setControls(0,0,true);
        for(int i=0;i<2000;i++)v.powertrain.solve(.0005f);
        assertTrue(Double.isFinite(engine.angularVelocity)&&engine.angularVelocity>0,name+" starter did not turn crank");
        assertTrue(engine.running,name+" did not start");
        System.out.println("[drag-check] "+name+" drives="+v.powertrain.driveCount()+" running="+engine.running
                +" startupRpm="+engine.angularVelocity*30/Math.PI+" scActive="+v.powertrain.superchargerActive(0));
        v.powertrain.clear();
    }
}
