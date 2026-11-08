// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import org.junit.jupiter.api.Test;

import java.io.BufferedWriter;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Bounded paired limiter-duty check using synthetic engine and turbo inputs. */
class TurboLimiterDutyTest {
    private static final double DT=(double)(float).0005f;
    private static final int FRAMES=8000;
    private static final NaturallyAspiratedEngineSolver.Parameters NA=new NaturallyAspiratedEngineSolver.Parameters(
            .3,800,6000,10,.02,0,400,200,new double[]{0,8000},new double[]{200,200});

    private record Summary(double cutFraction,double meanPower,double meanShaft,double meanTarget,
                           int cutFrames,int fireFrames,long rhsEvaluations,long axisCalls) {}

    private static List<Map<String,Object>> parts() {
        var turbo=new LinkedHashMap<String,Object>();
        turbo.put("inertia",1.1);turbo.put("frictionCoef",15.5);turbo.put("backPressureCoef",2e-6);turbo.put("maxExhaustPower",5000);
        turbo.put("wastegateStart",10.3);turbo.put("wastegateLimit",11.3);
        turbo.put("pressurePSI",List.of(List.of(0,-3.5),List.of(24000,-1.5),List.of(60000,22),List.of(90000,30),List.of(150000,34),List.of(200000,39),List.of(250000,45)));
        turbo.put("engineDef",List.of(List.of(0,0,.1),List.of(3000,1,1),List.of(8000,1,1)));
        var engine=new LinkedHashMap<String,Object>();
        engine.put("inertia",.3);engine.put("idleRPM",800);engine.put("maxRPM",6000);engine.put("friction",10);engine.put("dynamicFriction",.02);
        engine.put("starterTorque",0);engine.put("starterMaxRPM",400);engine.put("crankingRPM",200);engine.put("torque",List.of(List.of(0,200),List.of(8000,200)));
        engine.put("turbocharger","turbocharger");
        List<Object> table=List.of(List.of("type","name","inputName","inputIndex"),List.of("combustionEngine","engine","dummy",0));
        var root=new LinkedHashMap<String,Object>();root.put("powertrain",table);root.put("engine",engine);root.put("turbocharger",turbo);
        return List.of(root);
    }

    private static NaturallyAspiratedEngineSolver.State initialEngine() {
        var e=new NaturallyAspiratedEngineSolver.State();e.angularVelocity=5000*Math.PI/30;e.running=true;return e;
    }
    private static void equalEngine(NaturallyAspiratedEngineSolver.State a,NaturallyAspiratedEngineSolver.State b,int frame,String scenario) {
        assertEquals(Double.doubleToRawLongBits(a.angularVelocity),Double.doubleToRawLongBits(b.angularVelocity),scenario+" omega frame="+frame);
        assertEquals(Double.doubleToRawLongBits(a.combustionTorque),Double.doubleToRawLongBits(b.combustionTorque),scenario+" torque frame="+frame);
        assertEquals(Double.doubleToRawLongBits(a.actualThrottle),Double.doubleToRawLongBits(b.actualThrottle),scenario+" throttle frame="+frame);
        assertEquals(a.running,b.running,scenario+" running frame="+frame);
        assertEquals(a.limiterActive,b.limiterActive,scenario+" limiter frame="+frame);
    }
    private static BufferedWriter evidenceWriter() throws IOException {
        String configured=System.getProperty("tawami.limiterEvidenceDir");
        if(configured==null||configured.isBlank())return null;
        Path dir=Path.of(configured).toAbsolutePath();Files.createDirectories(dir);
        BufferedWriter writer=Files.newBufferedWriter(dir.resolve("limiter-duty.csv"),StandardCharsets.UTF_8,
                StandardOpenOption.CREATE_NEW,StandardOpenOption.WRITE);
        writer.write("case,frame,begin_omega,end_omega,actual_throttle,cut,combustion_torque,power_w,shaft_rad_s,target_psi,load_nm\n");
        return writer;
    }
    private static void csv(BufferedWriter writer,String scenario,int frame,double beginOmega,
                            NaturallyAspiratedEngineSolver.State e,ProjectTurboPreparedDriver driver,double load) throws IOException {
        if(writer==null)return;
        writer.write(scenario+","+frame+","+beginOmega+","+e.angularVelocity+","+e.actualThrottle+","+(e.limiterActive?1:0)+","+
                e.combustionTorque+","+driver.lastPower()+","+driver.omega()+","+driver.pressureTargetPSI()+","+load+"\n");
    }

    private static Summary run(String scenario,double load,ProjectTurboInputMapper.ScheduledInputs inputs,BufferedWriter writer) throws IOException {
        var engine=initialEngine();var control=initialEngine();
        var driver=new ProjectTurboPreparedDriver(engine,NA,inputs,new ManualGearboxSolver(new double[]{0,1}),0);
        int cutFrames=0,fireFrames=0,windowFrames=0,windowCut=0;double powerSum=0,shaftSum=0,targetSum=0;
        for(int frame=0;frame<FRAMES;frame++) {
            double beginOmega=engine.angularVelocity;
            driver.step(DT,1,false,load,1,0,false);
            NaturallyAspiratedEngineSolver.step(control,NA,DT,1,false,load,1);
            equalEngine(engine,control,frame,scenario);
            assertTrue(driver.active(),scenario+" observer active: "+driver.diagnostic());
            assertTrue(Double.isFinite(driver.omega())&&driver.omega()>=0,scenario+" finite shaft at frame="+frame);
            assertEquals(Double.doubleToRawLongBits(engine.angularVelocity),Double.doubleToRawLongBits(control.angularVelocity));
            if(engine.limiterActive) {
                cutFrames++;
                assertEquals(1,engine.actualThrottle,0,scenario+" limiter preserves commanded throttle at frame="+frame);
                assertEquals(0,engine.combustionTorque,0,scenario+" limiter cuts combustion at frame="+frame);
                assertEquals(0,driver.lastPower(),0,scenario+" limiter supplies no combustion power at frame="+frame);
            } else if(engine.combustionTorque>0) fireFrames++;
            if(frame>=FRAMES/2) {
                if(engine.limiterActive)windowCut++;
                windowFrames++;powerSum+=driver.lastPower();shaftSum+=driver.omega();targetSum+=driver.pressureTargetPSI();
            }
            csv(writer,scenario,frame,beginOmega,engine,driver,load);
        }
        assertTrue(cutFrames>0,scenario+" exercises limiter cut");assertTrue(fireFrames>0,scenario+" exercises combustion");
        long rhs=driver.rhsEvaluations(),calls=driver.axisStepCalls();
        assertTrue(rhs<=300000,scenario+" RHS budget: "+rhs);assertTrue(calls<=24000,scenario+" shaft-call budget: "+calls);
        return new Summary((double)windowCut/windowFrames,powerSum/windowFrames,shaftSum/windowFrames,targetSum/windowFrames,cutFrames,fireFrames,rhs,calls);
    }

    @Test void pairedLimiterDutyAndPowerRemainConsistentWithTheUnmodifiedNAOwner() throws Exception {
        var admission=me.mzy.tawami.assets.vehicle.PowertrainVehicleAssembler.admitTurbo(parts(),Map.of(),"engine");
        assertEquals(ProjectTurboInputMapper.Status.ADMITTED,admission.status(),admission.diagnostics().toString());
        BufferedWriter writer=evidenceWriter();
        Summary noLoad,loaded;
        try {
            noLoad=run("no_load",0,admission.inputs(),writer);
            loaded=run("loaded",100,admission.inputs(),writer);
        } finally {if(writer!=null)writer.close();}
        assertTrue(loaded.cutFraction()<noLoad.cutFraction(),"load reduces limiter duty");
        assertTrue(loaded.meanPower()>noLoad.meanPower(),"load raises mean positive combustion power");
    }

    @Test void limiterPreservesFullPartialAndReleasedOpeningButCutsCombustion() {
        for(double throttle:new double[]{1,.25,0}) {
            var e=initialEngine();e.angularVelocity=6001*Math.PI/30;
            var p=NaturallyAspiratedEngineSolver.prepare(e,NA,DT,throttle,false,0);
            assertTrue(p.limiterActive());assertEquals(throttle,p.actualThrottle());
            assertEquals(0,p.baseCombustionTorque());assertEquals(0,p.positiveCombustionPower());
            NaturallyAspiratedEngineSolver.advance(p);
            e.angularVelocity=5999*Math.PI/30;
            p=NaturallyAspiratedEngineSolver.prepare(e,NA,DT,throttle,false,0);
            assertFalse(p.limiterActive());assertEquals(200*throttle,p.baseCombustionTorque());
            NaturallyAspiratedEngineSolver.advance(p);
        }
    }
}
