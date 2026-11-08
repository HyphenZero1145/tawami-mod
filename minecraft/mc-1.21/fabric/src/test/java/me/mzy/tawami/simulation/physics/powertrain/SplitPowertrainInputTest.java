// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.assets.jbeam.powertrain.BaselinePowertrainParser;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.List;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;

class SplitPowertrainInputTest {
    private static Build compile(Map<String,Object> parameters) {
        return BaselinePowertrainCompiler.compile(SplitPowertrainRuntimeTest.devices(parameters,false,2,-1),
                SplitPowertrainRuntimeTest.body().wheels);
    }
    @Test void primaryPortIsStableAcrossDeviceOrderAndDefaultsAreReported() {
        var v=SplitPowertrainRuntimeTest.body();
        for(int port:new int[]{1,2}) for(int seed=0;seed<10;seed++) {
            var devices=SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",100,"primaryOutputID",port),false,2,-1);
            java.util.Collections.shuffle(devices,new java.util.Random(seed));
            var build=BaselinePowertrainCompiler.compile(devices,v.wheels);
            assertEquals(1,build.drives().size(),build.diagnostics().toString());
            var drive=build.drives().getFirst(); assertEquals(2,drive.split().inputRatio());
            for(int i=0;i<4;i++) assertEquals(i<2?port-1:2-port,drive.wheels().get(i).wheelIndex()/2);
        }
        var build=compile(Map.of("splitType","locked","lockTorque",100,"defaultVirtualInertia",.1));
        assertEquals(1,build.drives().size());
        String notices=build.diagnostics().toString();
        assertTrue(notices.contains("missing primaryOutputID defaults to 1"));
        assertTrue(notices.contains("missing defaultClutchRatio defaults to 1"));
        assertTrue(notices.contains("defaultVirtualInertia"));
    }
    @Test void malformedCoreFieldsOrUnintegratedSignalCannotSilentlyEnableDrive() {
        for(Map<String,Object> p:List.<Map<String,Object>>of(
                Map.of(),Map.of("splitType",List.of("locked"),"lockTorque",1),
                Map.of("splitType","locked"),Map.of("splitType","locked","lockTorque",-1),
                Map.of("splitType","locked","lockTorque",Double.NaN),
                Map.of("splitType","viscous","viscousCoef",1),
                Map.of("splitType","viscous","viscousCoef",-1,"viscousTorque",100),
                Map.of("splitType","locked","lockTorque",1,"primaryOutputID",1.5),
                Map.of("splitType","locked","lockTorque",1,"primaryOutputID",3),
                Map.of("splitType","locked","lockTorque",1,"defaultClutchRatio",1.1),
                Map.of("splitType","locked","lockTorque",1,"defaultClutchRatio",Double.NaN),
                Map.of("splitType","locked","lockTorque",1,"gearRatio",2),
                Map.of("splitType","locked","lockTorque",1,"tawamiClutchRatioSignal","awd")))
            assertTrue(compile(p).drives().isEmpty(),p.toString());
        assertEquals(1,compile(Map.of("splitType","viscous","viscousCoef",0,"viscousTorque",0)).drives().size());
    }
    @Test void symmetricBranchLocksCompileAsSeparateAxleCouplings() {
        var devices=SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",100),false,1,1);
        devices.set(5,new Device("differential","axle0","split",1,
                Map.of("diffType","activeLock","activeLockTorque",40)));
        devices.set(8,new Device("differential","axle1","split",2,
                Map.of("diffType","activeLock","activeLockTorque",60)));
        var build=BaselinePowertrainCompiler.compile(devices,SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1,build.drives().size(),build.diagnostics().toString());
        var drive=build.drives().getFirst();
        assertNotNull(drive.split());
        assertNull(drive.lsd(),"legacy accessor is reserved for a standalone axle coupling");
        assertEquals(List.of("axle0","axle1"),drive.axles().stream().map(a->a.device().name()).toList());
        assertEquals(2,build.diagnostics().stream().filter(d->d.contains("Tawami finite Coulomb axle lock")).count());
    }
    @Test void differentialRoleUsesDescendantsAndLocalMapCoefficientsPreserveSigns() {
        var viscousAxle=SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",100),false,1,1);
        viscousAxle.set(5,new Device("differential","axle0","split",1,
                Map.of("diffType","viscous","viscousCoef",10,"viscousTorque",20)));
        var axleBuild=BaselinePowertrainCompiler.compile(viscousAxle,SplitPowertrainRuntimeTest.body().wheels);
        assertTrue(axleBuild.drives().isEmpty());
        assertTrue(axleBuild.diagnostics().stream().anyMatch(d->d.contains("supported only as one standalone local coupling")),axleBuild.diagnostics().toString());

        var centerParams=Map.<String,Object>of("diffType","lsd","diffTorqueSplit",.65);
        var center=CenterPowertrainTest.devices(centerParams,false,2,-1);
        var centerBuild=BaselinePowertrainCompiler.compile(center,SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1,centerBuild.drives().size(),centerBuild.diagnostics().toString());
        assertNotNull(centerBuild.drives().getFirst().center());
        assertEquals(.65,centerBuild.drives().getFirst().center().leftShare());

        assertEquals(-2,LocalDifferentialMap.axle(-2,true));
        assertEquals(-3,LocalDifferentialMap.axle(3,false));
        assertEquals(4,LocalDifferentialMap.branch(2,1, -1, .5, false));
        assertEquals(-2,LocalDifferentialMap.branch(2,1, -1, 1, true));
        assertEquals(2,LocalDifferentialMap.split(-4,.5,-1,true));
        assertEquals(-2,LocalDifferentialMap.split(-4,.5,-1,false));
    }
    @Test void unsupportedViscousBranchAsymmetryNestedAxlesMissingPortsAndSharedWheelsAreRejected() {
        for(int mutation=0;mutation<5;mutation++) {
            var devices=SplitPowertrainRuntimeTest.devices(Map.of("splitType","locked","lockTorque",100),false,1,1);
            Device original=devices.get(5);
            if(mutation==0) devices.set(5,new Device(original.type(),original.name(),original.inputName(),original.inputIndex(),Map.of("diffType","viscous","viscousCoef",1,"viscousTorque",1)));
            if(mutation==1) devices.set(5,new Device(original.type(),original.name(),original.inputName(),original.inputIndex(),Map.of("diffTorqueSplit",.6)));
            if(mutation==2) devices.set(6,new Device("differential","nested","axle0",1,Map.of()));
            if(mutation==3) { original=devices.get(8); devices.set(8,new Device(original.type(),original.name(),original.inputName(),1,original.parameters())); }
            if(mutation==4) { original=devices.get(9); devices.set(9,new Device(original.type(),original.name(),original.inputName(),original.inputIndex(),Map.of("wheelName","W0"))); }
            var build=BaselinePowertrainCompiler.compile(devices,SplitPowertrainRuntimeTest.body().wheels);
            assertTrue(build.drives().isEmpty(),"mutation="+mutation+" "+build.diagnostics());
        }
    }
    @Test void parserResolvesVariablesBeforeSplitValidation() {
        var table=new java.util.ArrayList<Object>();
        table.add(List.of("type","name","inputName","inputIndex"));
        for(Device d:SplitPowertrainRuntimeTest.devices(Map.of("splitType","viscous","viscousCoef","$coef","viscousTorque",50),false,1,1))
            table.add(List.of(d.type(),d.name(),d.inputName(),d.inputIndex(),d.parameters()));
        var parsed=BaselinePowertrainParser.parsePart(Map.of("powertrain",table),Map.of("$coef",15.0));
        var build=BaselinePowertrainCompiler.compile(parsed,SplitPowertrainRuntimeTest.body().wheels);
        assertEquals(1,build.drives().size(),build.diagnostics().toString());
        assertEquals(15,((Number)build.drives().getFirst().split().device().parameters().get("viscousCoef")).doubleValue());
    }
}
