// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import com.google.gson.JsonObject;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import me.mzy.tawami.assets.jbeam.JBeamAssembler;
import me.mzy.tawami.assets.jbeam.JBeamLoader;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;
import static org.junit.jupiter.api.Assumptions.assumeTrue;

/** Local selected-data smoke check; assets remain external and unmodified. */
class CitybusTurboCompatibilityTest {
    @Test void zeroStartingTurboAutomaticallyBoostsReleasesAndResets() {
        String directory=System.getenv("TAWAMI_TEST_VEHICLES");
        assumeTrue(directory!=null && Files.isDirectory(Path.of(directory)),"requires locally owned vehicle data");
        var roots=List.of(Path.of(directory).toFile());
        for(String pc:List.of("base.pc","city.pc")) {
            var registry=new HashMap<String,JsonObject>();
            var configuration=JBeamLoader.loadConfiguration(roots,"citybus",pc,registry);
            assertNotNull(configuration);
            registry.values().forEach(part->part.remove("props"));
            var vehicle=new SoftBodyVehicle(null);
            assertTrue(new JBeamAssembler(roots).assembleVehicle("citybus",configuration,registry,vehicle));
            var pt=vehicle.powertrain;
            assertEquals(1,pt.driveCount(),pt.configurationDiagnostics().toString());
            assertTrue(pt.turboObservationActive(0),pc+": "+pt.turboObservationDiagnostic(0));
            assertEquals(0,pt.turboObservedSignedCurvePSI(0));
            pt.setControls(1,0,false);
            double peak=0,gain=1;
            // Neutral free-engine check, with real prepared combustion/limiter and converter owner.
            for(int i=0;i<8000;i++) {
                tick(vehicle);
                peak=Math.max(peak,pt.turboObservedPressurePSI(0));
                gain=Math.max(gain,pt.turboAppliedCombustionGain(0));
            }
            assertTrue(peak>1,pc+" failed to boost: "+peak);
            assertTrue(gain>1,pc+" missing combustion gain");
            pt.setControls(0,0,false);
            for(int i=0;i<400;i++)tick(vehicle);
            assertEquals(0,pt.turboObservedPressurePSI(0),1e-8,pc+" release");
            pt.setControls(1,0,false);
            for(int i=0;i<4000;i++)tick(vehicle);
            assertTrue(pt.turboObservedPressurePSI(0)>1,pc+" reopen");
            pt.reset();
            assertTrue(pt.turboObservationActive(0));
            assertEquals(0,pt.turboObservedAngularVelocity(0));
            assertEquals(0,pt.turboObservedPressurePSI(0));
            assertEquals(1,pt.turboAppliedCombustionGain(0));
            System.out.println("[citybus-turbo] "+pc+" peakPSI="+peak+" peakGain="+gain);
            pt.clear();
        }
    }
    private static void tick(SoftBodyVehicle vehicle) {
        Arrays.fill(vehicle.nodes.forceX,0);Arrays.fill(vehicle.nodes.forceY,0);Arrays.fill(vehicle.nodes.forceZ,0);
        vehicle.powertrain.solve(.0005f);
        var pt=vehicle.powertrain;
        assertTrue(pt.turboObservationActive(0),pt.turboObservationDiagnostic(0));
        assertTrue(Double.isFinite(pt.engineState(0).angularVelocity));
        assertTrue(Double.isFinite(pt.engineCombustionTorque(0)));
        assertTrue(Double.isFinite(pt.turboObservedAngularVelocity(0)));
        assertTrue(pt.turboObservedPressurePSI(0)>=0);
    }
}
