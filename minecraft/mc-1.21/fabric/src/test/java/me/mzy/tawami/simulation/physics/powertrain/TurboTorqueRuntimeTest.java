// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.electrics.ElectricSignals;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import java.nio.file.*;
import java.util.*;
import java.io.*;
import java.util.zip.GZIPOutputStream;
import static org.junit.jupiter.api.Assertions.*;

class TurboTorqueRuntimeTest {
    static final float DT=.0005f;
    @TempDir Path tempDir;
    private static long owners;
    private Path outputFile(String name)throws IOException{
        String configured=System.getenv("TAWAMI_TURBO_TEST_OUTPUT");
        Path dir=configured==null||configured.isBlank()?tempDir:Path.of(configured);
        Files.createDirectories(dir);
        return dir.resolve(name);
    }
    private record Graph(String id,List<Device> rows){}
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
    private static SoftBodyVehicle build(Graph graph,boolean equipped,boolean bad){
        return build(graph,equipped,bad,200);
    }
    private static SoftBodyVehicle build(Graph graph,boolean equipped,boolean bad,double clutchCapacity){
        var v=SplitPowertrainRuntimeTest.body();var root=new LinkedHashMap<String,Object>();var table=new ArrayList<Object>();
        table.add(List.of("type","name","inputName","inputIndex"));
        for(Device d:graph.rows){var p=new LinkedHashMap<>(d.parameters());
            if(p.containsKey("gearRatio"))p.put("gearRatio",1);
            // Qualified transfer witness: capacity must exceed boosted combustion.
            if(d.type().equals("frictionClutch")||d.type().equals("dctGearbox"))p.put("clutchTorque",clutchCapacity);
            if(d.name().equals("engine")){p.putAll(Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",200,"friction",5,"dynamicFriction",.01,"starterTorque",80,"starterMaxRPM",1200,"crankingRPM",200));if(equipped)p.put("turbocharger","turbo");}
            table.add(List.of(d.type(),d.name(),d.inputName(),d.inputIndex()));root.put(d.name(),p);
        }
        root.put("powertrain",table);
        root.put("turbo",Map.of("inertia",bad?-1.1:1.1,"frictionCoef",15.5,"backPressureCoef",2e-6,"maxExhaustPower",5000,
                "pressurePSI",List.of(List.of(0,-3.5),List.of(24000,-1.5),List.of(60000,22),List.of(90000,30),List.of(150000,34),List.of(200000,39),List.of(250000,45)),
                "engineDef",List.of(List.of(0,0,.1),List.of(3000,1,1),List.of(6000,1,1)),"wastegateStart",10.3,"wastegateLimit",11.3));
        me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.assembleInto(v.powertrain,List.of(root),Map.of());v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),graph.id+v.powertrain.configurationDiagnostics());
        v.powertrain.engineState(0).angularVelocity=3000*Math.PI/30;v.powertrain.engineState(0).running=true;
        return v;
    }
    private static void signals(SoftBodyVehicle v,boolean gain,boolean request){v.powertrain.setTurboReferenceMode(request?ProjectTurboPreparedDriver.SupplyMode.REQUEST:ProjectTurboPreparedDriver.SupplyMode.MECHANICAL,gain);v.electrics.set(ElectricSignals.THROTTLE_INPUT,.7);}
    private static double hub(SoftBodyVehicle v){double sum=0;for(int w=0;w<v.wheels.count;w++)sum+=v.wheels.getAngularVelocity(w);return sum;}
    private static double moment(SoftBodyVehicle v){return LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1);}
    private static double load(SoftBodyVehicle v){return v.powertrain.hasDualClutch(0)?v.powertrain.dualClutchTorque(0,0)+v.powertrain.dualClutchTorque(0,1):v.powertrain.hasConverter(0)?v.powertrain.converterTurbineTorque(0)+v.powertrain.converterHousingTorque(0):v.powertrain.transmittedTorque(0);}
    private static void tick(SoftBodyVehicle v,float dt,boolean check){
        SplitPowertrainRuntimeTest.clearForces(v);double before=v.powertrain.engineState(0).angularVelocity;
        v.powertrain.solve(dt,v.electrics.snapshot());owners++;
        var e=v.powertrain.engineState(0);
        if(check){
            double inertia=v.powertrain.hasDualClutch(0)||v.powertrain.hasConverter(0)?1.1:1;
            double driven=before+dt*(e.combustionTorque-load(v))/inertia;
            double expected=Math.copySign(Math.max(0,Math.abs(driven)-dt*5/inertia)/(1+dt*.01/inertia),driven);
            assertEquals(expected,e.angularVelocity,1e-9,"single post-transfer engine advance");
            double sum=0,absMom=0;for(int w=0;w<v.wheels.count;w++)sum+=SplitPowertrainRuntimeTest.torque(v,w);
            for(int i=0;i<v.nodes.count;i++)absMom+=Math.abs(v.nodes.posY[i]*v.nodes.forceZ[i])+Math.abs(v.nodes.posZ[i]*v.nodes.forceY[i]);
            assertEquals(0,moment(v),Math.max(.05,1e-5*absMom),"wheel and support/mount moments balance");
            double output=v.powertrain.hasDualClutch(0)?DualClutchPowertrainTest.weighted(v):v.powertrain.debugActiveRatio()*(v.powertrain.hasConverter(0)?v.powertrain.converterTurbineTorque(0):v.powertrain.transmittedTorque(0));
            assertEquals(output,sum,Math.max(.01,Math.abs(output)*1e-5),"independent node torque sum matches gear/channel output");
        }
        assertTrue(Double.isFinite(e.angularVelocity));assertTrue(Double.isFinite(e.combustionTorque));
        assertTrue(Double.isFinite(v.powertrain.turboObservedAngularVelocity(0)));
        LsdPowertrainRuntimeTest.integrate(v,dt);
        assertTrue(Double.isFinite(hub(v)));
    }
    @Test void gainReachesRealRotorForcesAcrossAllAdvanceBranches(){
        for(var graph:graphs())for(boolean request:new boolean[]{false,true}){
            var off=build(graph,true,false,1000);var on=build(graph,true,false,1000);
            for(var v:List.of(off,on)){signals(v,false,request);v.powertrain.selectGear(0,1);}
            for(int i=0;i<1000;i++){tick(off,DT,true);tick(on,DT,true);}
            assertEquals(off.powertrain.engineState(0).angularVelocity,on.powertrain.engineState(0).angularVelocity);
            signals(on,true,request);for(var v:List.of(off,on))v.powertrain.selectGear(0,2);
            double peakGain=1,maxHubDelta=0,maxCombustionDelta=0;
            for(int i=0;i<3000;i++){
                tick(off,DT,true);tick(on,DT,true);
                peakGain=Math.max(peakGain,on.powertrain.turboAppliedCombustionGain(0));maxHubDelta=Math.max(maxHubDelta,hub(on)-hub(off));
                maxCombustionDelta=Math.max(maxCombustionDelta,on.powertrain.engineCombustionTorque(0)-off.powertrain.engineCombustionTorque(0));
                assertTrue(on.powertrain.turboObservationActive(0),on.powertrain.turboObservationDiagnostic(0));
            }
            System.out.printf(Locale.ROOT,"runtime gain graph=%s request=%s peakGain=%.6f maxHubDelta=%.6f combustionDelta=%.6f%n",graph.id,request,peakGain,maxHubDelta,maxCombustionDelta);
            assertTrue(peakGain>1.05);assertTrue(maxHubDelta>=.1);assertTrue(maxCombustionDelta>0);
            on.powertrain.setEngineTorqueFactor(0,0);tick(on,DT,true);assertEquals(0,on.powertrain.engineCombustionTorque(0));
        }
        System.out.println("runtime gain paired ownerSteps="+owners);assertTrue(owners<=300000);
    }
    @Test void coordinatorUsesStartingGainAndPreboostSupplyAndFatalFallback(){
        var n=new NaturallyAspiratedEngineSolver.Parameters(1,800,6000,5,.01,80,1200,200,new double[]{0,6000},new double[]{200,200});
        var in=new ProjectTurboInputMapper.Inputs(1.1,15.5,2e-6,5000,10.3,11.3,6000,new double[]{0,24000,60000,250000},new double[]{-3.5,-1.5,22,45},new double[]{0,3000,6000},new double[]{.1,1,1});
        var scheduled=new ProjectTurboInputMapper.ScheduledInputs(in,ProjectTurboGateSchedule.from(Map.of("wastegateStart",10.3,"wastegateLimit",11.3),45,new ArrayList<>()));
        for(var supply:ProjectTurboPreparedDriver.SupplyMode.values()){
            var e=new NaturallyAspiratedEngineSolver.State();e.angularVelocity=3000*Math.PI/30;e.running=true;
            var d=new ProjectTurboPreparedDriver(e,n,scheduled,new ManualGearboxSolver(new double[]{0,1}),5000);
            double gain=ProjectTurboTorqueGain.fromSignedCurvePSI(d.pressurePSI()),omega=e.angularVelocity;
            d.step(DT,.5,false,0,.4,1,false,n.limiterMode(),supply,true);
            assertEquals(gain,d.lastCombustionGain());assertEquals(200*.5*.4*gain,e.combustionTorque,1e-10);
            assertEquals(200*.5*.4*omega,d.lastPower(),1e-9);assertEquals(1,d.preparedSteps());assertEquals(1,d.advancedSteps());
            d.step(.001,.5,false,0,.4,1,false,n.limiterMode(),supply,true);
            assertFalse(d.active());assertEquals(1,d.lastCombustionGain());assertEquals(40,e.combustionTorque,1e-10);
            d.step(DT,.5,false,0,.4,1,false,n.limiterMode(),supply,true);assertFalse(d.active());assertEquals(1,d.lastCombustionGain());assertEquals(3,d.advancedSteps());
            d.reset(5000);d.step(DT,.5,false,0,1,1,true,n.limiterMode(),supply,true);assertFalse(d.active());assertEquals(1,d.lastCombustionGain());
        }
        var huge=new NaturallyAspiratedEngineSolver.Parameters(1,800,6000,5,.01,0,1200,200,new double[]{0,6000},new double[]{1e308,1e308});
        var e=new NaturallyAspiratedEngineSolver.State();e.angularVelocity=3000*Math.PI/30;e.running=true;
        var d=new ProjectTurboPreparedDriver(e,huge,scheduled,new ManualGearboxSolver(new double[]{0,1}),5000);
        d.step(DT,1,false,0,1,1,false,huge.limiterMode(),ProjectTurboPreparedDriver.SupplyMode.MECHANICAL,true);
        assertFalse(d.active());assertTrue(d.diagnostic().contains("overflow"));assertEquals(1,d.lastCombustionGain());assertEquals(1,d.advancedSteps());assertTrue(Double.isFinite(e.angularVelocity));
    }
    @Test void automaticAdmissionResetAndUnavailableFallback(){
        var g=graphs().getFirst();var v=build(g,true,false);
        v.electrics.set(ElectricSignals.THROTTLE_INPUT,.7);v.powertrain.selectGear(0,1);
        for(int i=0;i<1000;i++)tick(v,DT,false);
        assertEquals("REQUEST",v.powertrain.debugTurboSupplyMode());assertEquals("ON",v.powertrain.debugTurboTorqueMode());
        assertTrue(v.powertrain.turboAppliedCombustionGain(0)>1.05);
        // Previously registered names, including an old immutable snapshot, cannot disable production.
        var old=v.electrics.snapshot();
        for(double value:new double[]{0,-1,.5,1,2}){
            v.electrics.set("tawami_turbo_torque_mode",value);v.electrics.set("tawami_turbo_supply_mode",value);
            v.powertrain.solve(DT,old);v.powertrain.solve(DT,v.electrics.snapshot());
            assertEquals("REQUEST",v.powertrain.debugTurboSupplyMode());assertEquals("ON",v.powertrain.debugTurboTorqueMode());
        }
        v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.MECHANICAL,false);
        v.electrics.resetValues();v.powertrain.reset();
        assertEquals("REQUEST",v.powertrain.debugTurboSupplyMode());assertEquals("ON",v.powertrain.debugTurboTorqueMode());
        assertEquals(0,v.powertrain.turboObservedAngularVelocity(0));assertEquals(1,v.powertrain.turboAppliedCombustionGain(0));
        // Restore the same qualified 3000rpm spool fixture; reset itself starts at idle.
        v.powertrain.engineState(0).angularVelocity=3000*Math.PI/30;
        v.electrics.set(ElectricSignals.THROTTLE_INPUT,.7);v.powertrain.selectGear(0,1);
        for(int i=0;i<1000;i++)tick(v,DT,false);
        assertTrue(v.powertrain.turboAppliedCombustionGain(0)>1.05);
        for(boolean bad:new boolean[]{false,true}){
            var unavailable=build(g,bad,bad);unavailable.electrics.set(ElectricSignals.THROTTLE_INPUT,.7);
            unavailable.powertrain.solve(DT,unavailable.electrics.snapshot());
            assertEquals("NA FALLBACK",unavailable.powertrain.debugTurboTorqueMode());assertEquals(1,unavailable.powertrain.turboAppliedCombustionGain(0));
        }
        var declarations=v.powertrain.inputDevices();v.powertrain.clear();
        assertEquals("NA FALLBACK",v.powertrain.debugTurboTorqueMode());assertEquals(0,v.powertrain.driveCount());
        v.powertrain.addSpecs(declarations);v.powertrain.finalizeSetup();
        assertEquals("NA FALLBACK",v.powertrain.debugTurboTorqueMode(),"legacy addSpecs cannot invent lost turbo dictionaries");
        assertEquals(1,v.powertrain.turboAppliedCombustionGain(0));
    }
    @Test void automaticRuntimeMatchesAcceptedReferenceAcrossAllBranches(){
        for(var graph:graphs()){
            var automatic=build(graph,true,false,1000);var reference=build(graph,true,false,1000);
            // No turbo command, signal or reference override on the automatic vehicle.
            automatic.electrics.set(ElectricSignals.THROTTLE_INPUT,.7);signals(reference,true,true);
            for(var v:List.of(automatic,reference))v.powertrain.selectGear(0,1);
            double peak=1;
            for(int i=0;i<2000;i++){
                if(i==1000)for(var v:List.of(automatic,reference))v.powertrain.selectGear(0,2);
                tick(automatic,DT,true);tick(reference,DT,true);
                assertEquals(reference.powertrain.engineState(0).angularVelocity,automatic.powertrain.engineState(0).angularVelocity);
                assertEquals(reference.powertrain.engineCombustionTorque(0),automatic.powertrain.engineCombustionTorque(0));
                assertEquals(reference.powertrain.turboObservedAngularVelocity(0),automatic.powertrain.turboObservedAngularVelocity(0));
                assertEquals(hub(reference),hub(automatic));
                for(int w=0;w<automatic.wheels.count;w++)assertEquals(SplitPowertrainRuntimeTest.torque(reference,w),SplitPowertrainRuntimeTest.torque(automatic,w));
                peak=Math.max(peak,automatic.powertrain.turboAppliedCombustionGain(0));
            }
            assertTrue(peak>1.05,graph.id);assertEquals("ON",automatic.powertrain.debugTurboTorqueMode());
        }
    }
    @Test void coupledHalfStepWitness()throws Exception{
        Path path=outputFile("coupled.csv.gz");
        try(var out=new PrintWriter(new OutputStreamWriter(new GZIPOutputStream(Files.newOutputStream(path,StandardOpenOption.CREATE_NEW,StandardOpenOption.WRITE)),java.nio.charset.StandardCharsets.UTF_8))){
            out.println("graph,time,rpm_coarse,rpm_fine,hub_coarse,hub_fine,q_coarse,q_fine");
            for(int index:new int[]{0,4,6}){
                var g=graphs().get(index);var a=build(g,true,false);var b=build(g,true,false);
                for(var v:List.of(a,b)){signals(v,true,true);v.powertrain.selectGear(0,2);}
                double ta=0,tb=0,maxR=0,maxH=0,sumRA=0,sumRB=0,sumHA=0,sumHB=0,sumQA=0,sumQB=0;int means=0;
                for(int sample=1;sample<=600;sample++){
                    double end=sample*.01;
                    while(ta<end){float h=(float)Math.min(DT,end-ta);if(h<=0)break;tick(a,h,true);ta+=h;}
                    while(tb<end){float h=(float)Math.min(DT/2,end-tb);if(h<=0)break;tick(b,h,true);tb+=h;}
                    double ra=a.powertrain.engineState(0).angularVelocity*30/Math.PI,rb=b.powertrain.engineState(0).angularVelocity*30/Math.PI,ha=hub(a),hb=hub(b),qa=a.powertrain.turboObservedSignedCurvePSI(0),qb=b.powertrain.turboObservedSignedCurvePSI(0);
                    if(!a.powertrain.engineState(0).limiterActive&&!b.powertrain.engineState(0).limiterActive){maxR=Math.max(maxR,Math.abs(ra-rb));maxH=Math.max(maxH,Math.abs(ha-hb));}
                    if(sample>500){sumRA+=ra;sumRB+=rb;sumHA+=ha;sumHB+=hb;sumQA+=qa;sumQB+=qb;means++;}
                    out.printf(Locale.ROOT,"%s,%.2f,%.12g,%.12g,%.12g,%.12g,%.12g,%.12g%n",g.id,end,ra,rb,ha,hb,qa,qb);
                }
                System.out.printf(Locale.ROOT,"runtime convergence graph=%s meanRPMdiff=%.6f meanHubDiff=%.6f meanQdiff=%.6f maxRPMdiff=%.6f maxHubDiff=%.6f%n",g.id,Math.abs(sumRA-sumRB)/means,Math.abs(sumHA-sumHB)/means,Math.abs(sumQA-sumQB)/means,maxR,maxH);
                assertTrue(Math.abs(sumRA-sumRB)/means<=Math.max(50,.02*Math.abs(sumRB)/means));assertTrue(Math.abs(sumHA-sumHB)/means<=Math.max(1,.02*Math.abs(sumHB)/means));assertTrue(Math.abs(sumQA-sumQB)/means<=.3);assertTrue(maxR<=100);assertTrue(maxH<=2);
            }
        }
        System.out.println("runtime convergence cumulative ownerSteps="+owners);assertTrue(owners<=300000);
    }
}
