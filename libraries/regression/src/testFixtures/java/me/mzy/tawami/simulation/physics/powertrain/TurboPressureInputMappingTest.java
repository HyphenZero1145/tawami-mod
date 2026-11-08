// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;
import org.junit.jupiter.api.Test;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class TurboPressureInputMappingTest {
    private static ProjectTurboInputMapper.ScheduledAdmission admit(Object rate) {
        var turbo=new LinkedHashMap<String,Object>();
        turbo.putAll(Map.of("inertia",1,"frictionCoef",10,"backPressureCoef",1e-6,"maxExhaustPower",1500,
                "pressurePSI",List.of(List.of(0,-3),List.of(60000,20)),"engineDef",List.of(List.of(0,0,0),List.of(6000,1,1))));
        if(rate!=null)turbo.put("pressureRatePSI",rate);
        return me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitTurbo(List.of(Map.of("powertrain",List.of(List.of("type","name","inputName","inputIndex"),List.of("combustionEngine","engine","dummy",0)),
                "engine",Map.of("maxRPM",6000,"turbocharger","turbo"),"turbo",turbo)),Map.of(),"engine");
    }
    @Test void missingRateUsesProjectDefaultAndAuthoredRatesAndModifiersAreResolved() {
        for(Object rate:new Object[]{25,35,"$=20+5"}) {
            var a=admit(rate);assertEquals(ProjectTurboInputMapper.Status.ADMITTED,a.status(),a.diagnostics().toString());
            assertEquals(rate.equals(35)?35:25,a.inputs().base().pressureRiseRatePSI());
        }
        var missing=admit(null);assertEquals(ProjectTurboInputMapper.Status.ADMITTED,missing.status());
        assertEquals(25,missing.inputs().base().pressureRiseRatePSI());assertTrue(missing.diagnostics().toString().contains("project default pressureRatePSI=25"));
        for(Object rate:new Object[]{0,-1,"bad",Double.NaN,Double.POSITIVE_INFINITY})assertEquals(ProjectTurboInputMapper.Status.INVALID_INPUT,admit(rate).status());
    }
}
