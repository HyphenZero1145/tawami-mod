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

/** Optional owned-data diagnostic; prescribed crank/hubs are a bench, not road physics. */
class VivaceTurboReviewTest {
    private static final float DT=.0005f;
    private static SoftBodyVehicle load() {
        String location=System.getenv("TAWAMI_TEST_VEHICLES");
        assumeTrue(location!=null&&Files.isDirectory(Path.of(location)),"local owned vehicle corpus required");
        var roots=List.of(Path.of(location).toFile());
        var registry=new LinkedHashMap<String,JsonObject>();var config=new LinkedHashMap<String,String>();
        assertTrue(JBeamLoader.loadVehicle(roots,"vivace","vivace_S_410q_DCT.pc",registry,config));
        registry.values().forEach(p->p.remove("props"));
        var v=new SoftBodyVehicle(null);
        assertTrue(new JBeamAssembler(roots).assembleVehicle("vivace",config,registry,v));
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        assertTrue(v.powertrain.turboObservationActive(0),v.powertrain.turboObservationDiagnostic(0));
        assertTrue(v.powertrain.hasDualClutch(0));
        return v;
    }
    private static void step(SoftBodyVehicle v) {
        SplitPowertrainRuntimeTest.clearForces(v);v.powertrain.solve(DT);
        assertTrue(v.powertrain.turboObservationActive(0),v.powertrain.turboObservationDiagnostic(0));
        assertTrue(Float.isFinite(v.powertrain.debugEngineRPM()));
    }
    @Test void fixedCrankPressureRelease() {
        for(double rpm:new double[]{3000,5000}) {
            var v=load();v.powertrain.setControls(1,0);
            for(int i=0;i<20000;i++){v.powertrain.engineState(0).angularVelocity=rpm*Math.PI/30;step(v);}
            double peak=v.powertrain.debugTurboPressureTargetPSI();assertTrue(peak>1);
            double t90=Double.NaN,t10=Double.NaN,t1=Double.NaN,t0=Double.NaN;
            System.out.printf(Locale.ROOT,"VIVACE release rpm=%.0f peakPSI=%.6f combustionNm=%.6f gain=%.6f capacityNm=%.6f%n",rpm,peak,v.powertrain.debugCombustionTorque(),v.powertrain.debugTurboTorqueGain(),v.powertrain.debugClutchNominalCapacity());
            v.powertrain.setControls(0,0);
            for(int i=1;i<=60000;i++) {
                v.powertrain.engineState(0).angularVelocity=rpm*Math.PI/30;step(v);
                double p=v.powertrain.debugTurboPressureTargetPSI(),t=i*(double)DT;
                if(Double.isNaN(t90)&&p<=peak*.9)t90=t;
                if(Double.isNaN(t10)&&p<=peak*.1)t10=t;
                if(Double.isNaN(t1)&&p<=1)t1=t;
                if(Double.isNaN(t0)&&p==0)t0=t;
                if(i==2000||i==6000||i==20000)System.out.printf(Locale.ROOT,"VIVACE decay rpm=%.0f seconds=%.3f psi=%.6f%n",rpm,t,p);
            }
            System.out.printf(Locale.ROOT,"VIVACE decayTimes rpm=%.0f t90=%.6f t10=%.6f t90to10=%.6f to1psi=%.6f toZero=%.6f%n",rpm,t90,t10,t10-t90,t1,t0);
            v.clear();
        }
    }
    // Prescribe rigid rotation of the authored hubs about each wheel axle.
    private static void hubs(SoftBodyVehicle v,double speed) {
        Arrays.fill(v.nodes.velX,0);Arrays.fill(v.nodes.velY,0);Arrays.fill(v.nodes.velZ,0);
        var w=v.wheels;var n=v.nodes;
        for(int wheel=0;wheel<w.count;wheel++) {
            int a=w.node1[wheel],b=w.node2[wheel];
            double x=n.posX[b]-n.posX[a],y=n.posY[b]-n.posY[a],z=n.posZ[b]-n.posZ[a];
            double scale=(w.wheelDir[wheel]>=0?1:-1)*speed/Math.sqrt(x*x+y*y+z*z);
            x*=scale;y*=scale;z*=scale;
            for(int ray=0;ray<w.numRays[wheel];ray++)for(int id:new int[]{w.hubInnerNodes[wheel*WheelContainer.MAX_RAYS+ray],w.hubOuterNodes[wheel*WheelContainer.MAX_RAYS+ray]}) {
                double rx=n.posX[id]-n.posX[a],ry=n.posY[id]-n.posY[a],rz=n.posZ[id]-n.posZ[a];
                n.velX[id]=(float)(y*rz-z*ry);n.velY[id]=(float)(z*rx-x*rz);n.velZ[id]=(float)(x*ry-y*rx);
            }
        }
    }
    @Test void prescribedSecondGearLoadSeparatesClutchSlipFromWheelAcceleration() {
        for(boolean boost:new boolean[]{false,true}) {
            var v=load();
            var drive=BaselinePowertrainCompiler.compile(v.powertrain.inputDevices(),v.wheels).drives().getFirst();
            var ratios=(List<?>)drive.gearbox().parameters().get("gearRatios");
            int neutral=0;while(((Number)ratios.get(neutral)).doubleValue()!=0)neutral++;
            int second=neutral+2;double ratio=((Number)ratios.get(second)).doubleValue();
            // Splitshaft input follows its primary axle; summing both axles would
            // count the prescribed speed twice (unlike a weighted center diff).
            double map=0;
            for(int i=0;i<drive.wheels().size();i++) {
                if(drive.split()!=null&&(i<drive.split().firstPrimary()||i>=drive.split().firstSecondary()))continue;
                var link=drive.wheels().get(i);map+=link.ratio()*link.share();
            }
            double speed=3000*Math.PI/30/(ratio*map);
            v.powertrain.selectGear(0,second);v.powertrain.setControls(1,0);
            v.powertrain.setTurboReferenceMode(ProjectTurboPreparedDriver.SupplyMode.REQUEST,boost);
            v.powertrain.engineState(0).angularVelocity=3000*Math.PI/30;
            double maxSlip=0,maxRpm=0;
            for(int i=0;i<10000;i++) {
                hubs(v,speed);step(v);
                assertEquals(3000,v.powertrain.debugTargetInputRPM(),2);
                if(i>1000){maxSlip=Math.max(maxSlip,Math.abs(v.powertrain.debugSelectedSlipRPM()));maxRpm=Math.max(maxRpm,v.powertrain.debugEngineRPM());}
            }
            System.out.printf(Locale.ROOT,"VIVACE second boost=%s maxRPM=%.6f maxSlipRPM=%.6f finalRPM=%.6f torqueNm=%.6f capacityNm=%.6f source=%s psi=%.6f gain=%.6f%n",boost,maxRpm,maxSlip,v.powertrain.debugEngineRPM(),v.powertrain.debugCombustionTorque(),v.powertrain.debugClutchNominalCapacity(),v.powertrain.debugClutchCapacitySource(),v.powertrain.debugTurboPressureTargetPSI(),v.powertrain.debugTurboTorqueGain());
            v.clear();
        }
    }
}
