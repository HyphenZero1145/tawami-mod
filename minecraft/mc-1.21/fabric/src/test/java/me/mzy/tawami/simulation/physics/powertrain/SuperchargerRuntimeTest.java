// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import java.nio.file.*;
import java.util.*;
import static org.junit.jupiter.api.Assertions.*;

class SuperchargerRuntimeTest {
    private static final float DT=.0005f;
    private record Graph(String id,List<Device> rows) {}
    private static List<Device> open(boolean lsd){return List.of(
            new Device("combustionEngine","engine","dummy",0,Map.of()),
            new Device("frictionClutch","clutch","engine",1,Map.of("clutchTorque",200)),
            new Device("manualGearbox","box","clutch",1,Map.of("gearRatios",List.of(-2,0,2))),
            new Device("torsionReactor","mount","box",1,SplitPowertrainRuntimeTest.mount(0,1)),
            new Device("differential","diff","mount",1,lsd?Map.of("diffType","lsd","gearRatio",1,"lsdPreload",20,"lsdLockCoef",.2):Map.of("diffType","open","gearRatio",1)),
            new Device("shaft","left","diff",1,Map.of("wheelName","W0")),
            new Device("shaft","right","diff",2,Map.of("wheelName","W1")));}
    private static List<Device> fluid(boolean center){
        var rows=CenterPowertrainTest.devices(center?CenterPowertrainTest.parameters(15,50,1.8,.5):Map.of("diffType","open"),true,1,1);
        rows.set(1,new Device("torqueConverter","clutch","engine",1,OtherTransmissionPowertrainTest.FLUID));
        rows.set(2,new Device("automaticGearbox","box","clutch",1,OtherTransmissionPowertrainTest.DIRECTIONS));return rows;
    }
    private static List<Graph> graphs(){return List.of(new Graph("open",open(false)),new Graph("lsd",open(true)),
            new Graph("center",CenterPowertrainTest.devices(CenterPowertrainTest.parameters(15,50,1.8,.5),true,1,1)),
            new Graph("split",SplitPowertrainRuntimeTest.devices(Map.of("splitType","viscous","viscousCoef",10,"viscousTorque",50),true,1,1)),
            new Graph("dct",DualClutchPowertrainTest.rows(false,true)),new Graph("dct-center",DualClutchPowertrainTest.rows(true,true)),
            new Graph("hydraulic",fluid(false)),new Graph("hydraulic-center",fluid(true)));}
    private static final Map<String,Object> SC=Map.of("type","roots","gearRatio",2,"pressurePSIPer1kRPM",5.2,
            "pressureRatePSI",250,"clutchEngageRPM",0,"crankLossPer1kRPM",.04,"maxRPM",16000,
            "boostController",List.of(List.of("throttle","boost"),List.of(0,.2),List.of(100,1)));
    private static SoftBodyVehicle build(Graph graph, boolean sc){ return build(graph,sc,false,false); }
    private static SoftBodyVehicle build(Graph graph, boolean sc,boolean turbo,boolean invalidSC){
        return build(graph,selectedRoot(graph,sc,turbo,invalidSC,null,null));
    }
    private static SoftBodyVehicle build(Graph graph, Map<String,Object> root){
        var v=SplitPowertrainRuntimeTest.body();
        me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.assembleInto(v.powertrain,List.of(root),Map.of());v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),graph.id+v.powertrain.configurationDiagnostics());
        v.powertrain.engineState(0).angularVelocity=3000*Math.PI/30;v.powertrain.engineState(0).running=true;return v;
    }
    private static LinkedHashMap<String,Object> selectedRoot(Graph graph,boolean sc,boolean turbo,boolean invalidSC,Double authoredClutch,String limiterType){
        var root=new LinkedHashMap<String,Object>();var table=new ArrayList<Object>();
        table.add(List.of("type","name","inputName","inputIndex"));
        for(Device d:graph.rows){var p=new LinkedHashMap<>(d.parameters());
            if(p.containsKey("gearRatio"))p.put("gearRatio",1);
            if(d.type().equals("frictionClutch")||d.type().equals("dctGearbox")){p.remove("clutchTorque");if(authoredClutch!=null)p.put("clutchTorque",authoredClutch);}
            if(d.name().equals("engine")){
                p.putAll(Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",200,"friction",5,"dynamicFriction",.01,"starterTorque",80,"starterMaxRPM",1200,"crankingRPM",200));
                if(sc)p.put("supercharger","sc");
                if(turbo)p.put("turbocharger","turbo");
                if(limiterType!=null)p.put("revLimiterType",limiterType);
            }
            table.add(List.of(d.type(),d.name(),d.inputName(),d.inputIndex()));root.put(d.name(),p);
        }
        root.put("powertrain",table);if(sc){var invalid=new LinkedHashMap<String,Object>(SC);if(invalidSC)invalid.put("gearRatio",-2);root.put("sc",invalidSC?invalid:SC);}
        if(turbo)root.put("turbo",Map.of("inertia",1.1,"frictionCoef",15.5,"backPressureCoef",2e-6,"maxExhaustPower",5000,
                "pressurePSI",List.of(List.of(0,-3.5),List.of(24000,-1.5),List.of(60000,22),List.of(90000,30),List.of(150000,34),List.of(200000,39),List.of(250000,45)),
                "engineDef",List.of(List.of(0,0,.1),List.of(3000,1,1),List.of(6000,1,1)),"wastegateStart",10.3,"wastegateLimit",11.3));
        return root;
    }
    private static double hub(SoftBodyVehicle v){double sum=0;for(int w=0;w<v.wheels.count;w++)sum+=v.wheels.getAngularVelocity(w);return sum;}
    private static double load(SoftBodyVehicle v){return v.powertrain.hasDualClutch(0)?v.powertrain.dualClutchTorque(0,0)+v.powertrain.dualClutchTorque(0,1):v.powertrain.hasConverter(0)?v.powertrain.converterTurbineTorque(0)+v.powertrain.converterHousingTorque(0):v.powertrain.transmittedTorque(0);}
    private static void tick(SoftBodyVehicle v){SplitPowertrainRuntimeTest.clearForces(v);double before=v.powertrain.engineState(0).angularVelocity;v.powertrain.solve(DT,v.electrics.snapshot());
        var e=v.powertrain.engineState(0);double inertia=v.powertrain.hasDualClutch(0)||v.powertrain.hasConverter(0)?1.1:1;
        double driven=before+DT*(e.combustionTorque-load(v))/inertia;
        double expected=Math.copySign(Math.max(0,Math.abs(driven)-DT*5/inertia)/(1+DT*(.01+.04*200*30/Math.PI/1000)/inertia),driven);
        assertEquals(expected,e.angularVelocity,1e-9,"one post-transfer engine advance incl. SC shaft loss");
        double sum=0,absMoment=0;for(int w=0;w<v.wheels.count;w++)sum+=SplitPowertrainRuntimeTest.torque(v,w);
        for(int n=0;n<v.nodes.count;n++)absMoment+=Math.abs(v.nodes.posY[n]*v.nodes.forceZ[n])+Math.abs(v.nodes.posZ[n]*v.nodes.forceY[n]);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),Math.max(.05,1e-5*absMoment),"wheel and reaction moments balance");
        double output=v.powertrain.hasDualClutch(0)?DualClutchPowertrainTest.weighted(v):v.powertrain.debugActiveRatio()*(v.powertrain.hasConverter(0)?v.powertrain.converterTurbineTorque(0):v.powertrain.transmittedTorque(0));
        assertEquals(output,sum,Math.max(.01,Math.abs(output)*1e-5),"wheel torque sums to the active transmission channel");
        LsdPowertrainRuntimeTest.integrate(v,DT);assertTrue(Double.isFinite(hub(v)));
    }
    @ParameterizedTest
    @EnumSource(NaturallyAspiratedEngineSolver.LimiterMode.class)
    void automaticallyAdmittedSuperchargerCouplesAcrossEveryDriveBranch(
            NaturallyAspiratedEngineSolver.LimiterMode mode, @org.junit.jupiter.api.io.TempDir Path outputDir) throws Exception {
        var summaries=new ArrayList<String>();
        String limiterType=mode.name().toLowerCase(Locale.ROOT);
        long ownerSteps=0;
        for(var graph:graphs()){
            var v=build(graph,selectedRoot(graph,true,false,false,null,limiterType));
            v.electrics.set(ElectricSignals.THROTTLE_INPUT,.7);v.powertrain.selectGear(0,1);
            var refState=new NaturallyAspiratedEngineSolver.State();refState.angularVelocity=3000*Math.PI/30;refState.running=true;
            double inertia=v.powertrain.hasDualClutch(0)||v.powertrain.hasConverter(0)?1.1:1;
            var base=new NaturallyAspiratedEngineSolver.Parameters(inertia,800,6000,5,.01,80,1200,200,new double[]{0,6000},new double[]{200,200},mode);
            var ref=new ProjectSuperchargerPreparedDriver(refState,base,new ProjectSuperchargerPreparedDriver.Inputs(2,5.2,250,16000.,.04,new double[]{0,100},new double[]{.2,1}));
            double peakPressure=0,peakGain=1,peakHub=0;int active=0;
            for(int i=0;i<2000;i++){
                if(i==1000)v.powertrain.selectGear(0,2);
                double beforeRPM=v.powertrain.engineState(0).angularVelocity*30/Math.PI;
                tick(v);
                ownerSteps++;
                ref.step(DT,(double).7f,false,load(v),1);
                if(i==0){
                    if(v.powertrain.hasConverter(0))assertEquals("lockup authored",v.powertrain.debugClutchCapacitySource());
                    else {
                        assertEquals("boost reserve default",v.powertrain.debugClutchCapacitySource());
                        assertEquals(ProjectTurboClutchCapacity.baseDefault(200)*ref.maximumCombustionGain(),
                                v.powertrain.debugClutchNominalCapacity(),1e-4,graph.id+" analytic SC dry-capacity reserve");
                    }
                }
                assertEquals(refState.angularVelocity,v.powertrain.engineState(0).angularVelocity,1e-8,graph.id+" engine trajectory");
                assertEquals(refState.combustionTorque,v.powertrain.engineCombustionTorque(0),1e-8,graph.id+" combustion");
                assertEquals(ref.pressurePSI(),v.powertrain.superchargerPressurePSI(0),1e-10,graph.id+" pressure");
                assertTrue(v.powertrain.superchargerActive(0),v.powertrain.superchargerDiagnostic(0));
                assertEquals(mode.name(),v.powertrain.debugEngineLimiterType());
                assertTrue(Double.isFinite(beforeRPM));active++;
                peakPressure=Math.max(peakPressure,v.powertrain.superchargerPressurePSI(0));peakGain=Math.max(peakGain,v.powertrain.superchargerAppliedCombustionGain(0));peakHub=Math.max(peakHub,Math.abs(hub(v)));
            }
            assertTrue(peakPressure>0,graph.id);assertTrue(peakGain>1,graph.id);assertTrue(peakHub>0,graph.id);
            summaries.add(String.format(Locale.ROOT,"{\"graph\":\"%s\",\"steps\":%d,\"peakPressurePSI\":%.17g,\"peakGain\":%.17g,\"peakAbsHubRadPerSec\":%.17g}",graph.id,active,peakPressure,peakGain,peakHub));
        }
        Path out=outputDir.resolve("runtime.json");
        Files.writeString(out,"{\"dtSeconds\":0.0005,\"graphs\":["+String.join(",",summaries)+"],\"ownerSteps\":"+ownerSteps+"}\n",StandardOpenOption.CREATE_NEW);
        System.out.println(Files.readString(out)); // Saved JUnit stdout is this run's evidence; historical receipt stays intact.
        assertTrue(ownerSteps<=40000);
    }
    @Test void invalidAndCombinedAdmissionFallBackWithoutInventedBoost() {
        var graph=graphs().getFirst();
        for(var v:List.of(build(graph,false,false,false),build(graph,true,false,true),build(graph,true,true,false))){
            v.electrics.set(ElectricSignals.THROTTLE_INPUT,.7);v.powertrain.solve(DT,v.electrics.snapshot());
            assertFalse(v.powertrain.superchargerActive(0));assertEquals(1,v.powertrain.superchargerAppliedCombustionGain(0));
            assertEquals(0,v.powertrain.superchargerPressurePSI(0));assertFalse(v.powertrain.superchargerDiagnostic(0).isBlank());
        }
    }
    @Test void resetRebuildAndOverlongStepHaveDefinedAutomaticLifecycle() {
        var graph=graphs().getFirst();var v=build(graph,true);v.electrics.set(ElectricSignals.THROTTLE_INPUT,.7);
        for(int i=0;i<200;i++)v.powertrain.solve(DT,v.electrics.snapshot());
        assertTrue(v.powertrain.superchargerPressurePSI(0)>0);
        var oldParts=v.powertrain.inputDevices();v.powertrain.reset();
        assertEquals(0,v.powertrain.superchargerPressurePSI(0));assertEquals(1,v.powertrain.superchargerAppliedCombustionGain(0));
        v.powertrain.engineState(0).angularVelocity=3000*Math.PI/30;v.powertrain.engineState(0).running=true;
        v.powertrain.solve(DT,v.electrics.snapshot());assertTrue(v.powertrain.superchargerPressurePSI(0)>0);
        var beforeFailure=new NaturallyAspiratedEngineSolver.State();beforeFailure.angularVelocity=v.powertrain.engineState(0).angularVelocity;
        beforeFailure.running=v.powertrain.engineState(0).running;
        v.powertrain.solve(.001f,v.electrics.snapshot());
        assertFalse(v.powertrain.superchargerActive(0));assertEquals(1,v.powertrain.superchargerAppliedCombustionGain(0));
        assertEquals(0,v.powertrain.superchargerPressurePSI(0));assertFalse(v.powertrain.superchargerDiagnostic(0).isBlank());
        var naParams=new NaturallyAspiratedEngineSolver.Parameters(1,800,6000,5,.01,80,1200,200,new double[]{0,6000},new double[]{200,200});
        NaturallyAspiratedEngineSolver.advance(NaturallyAspiratedEngineSolver.prepare(beforeFailure,naParams,(double).001f,(double).7f,false,load(v),1,NaturallyAspiratedEngineSolver.LimiterMode.HARD));
        assertEquals(beforeFailure.angularVelocity,v.powertrain.engineState(0).angularVelocity,1e-9,"failed SC step falls through to NA in same frame");
        assertEquals(beforeFailure.combustionTorque,v.powertrain.engineCombustionTorque(0),1e-9);
        v.powertrain.clear();me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.assembleInto(v.powertrain,List.of(selectedRoot(graph,true,false,false,null,null)),Map.of());v.powertrain.finalizeSetup();
        v.powertrain.engineState(0).angularVelocity=3000*Math.PI/30;v.powertrain.engineState(0).running=true;
        v.powertrain.setControls(.7f,0f,false);v.powertrain.solve(DT);
        assertTrue(v.powertrain.superchargerActive(0));assertTrue(v.powertrain.superchargerPressurePSI(0)>0);
        var declarations=v.powertrain.inputDevices();v.powertrain.clear();v.powertrain.addSpecs(declarations);v.powertrain.finalizeSetup();
        assertFalse(v.powertrain.superchargerActive(0));assertEquals(1,v.powertrain.superchargerAppliedCombustionGain(0));
        assertEquals("not equipped",v.powertrain.superchargerDiagnostic(0));
        assertFalse(oldParts.isEmpty());
    }
    @Test void authoredDryCapacityIsRetained() {
        var root=selectedRoot(graphs().getFirst(),true,false,false,333.0,null);
        var v=SplitPowertrainRuntimeTest.body();me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.assembleInto(v.powertrain,List.of(root),Map.of());v.powertrain.finalizeSetup();
        var clutch=v.powertrain.inputDevices().stream().filter(d->d.type().equals("frictionClutch")).findFirst().orElseThrow();
        assertEquals(333.0,((Number)clutch.parameters().get("clutchTorque")).doubleValue(),0.0);
        v.electrics.set(ElectricSignals.THROTTLE_INPUT,.7);v.powertrain.solve(DT,v.electrics.snapshot());
        assertEquals("authored",v.powertrain.debugClutchCapacitySource());assertEquals(333,v.powertrain.debugClutchNominalCapacity(),1e-5);
    }
}
