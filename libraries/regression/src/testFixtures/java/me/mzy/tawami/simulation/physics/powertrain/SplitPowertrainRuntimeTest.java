// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.WheelContainer;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.*;
import org.junit.jupiter.api.Test;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;

/** Four independent soft-body hub/tire rotors; all data and supports are synthetic. */
class SplitPowertrainRuntimeTest {
    static Device d(String type,String name,String parent,int port,Map<String,Object> p) {
        return new Device(type,name,parent,port,p);
    }
    static List<Device> devices(Map<String,Object> split, boolean mounts, double rp, double rs) {
        var rows=new ArrayList<>(List.of(
                d("combustionEngine","engine","dummy",0,Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100)),
                d("frictionClutch","clutch","engine",1,Map.of("clutchTorque",200)),
                d("manualGearbox","box","clutch",1,Map.of("gearRatios",List.of(-2,0,2))),
                d(mounts?"torsionReactor":"shaft","up","box",1,mounts?mount(0,2):Map.of("gearRatio",2)),
                d("splitShaft","split","up",1,split)));
        for (int b=0;b<2;b++) {
            String parent="split";
            if (mounts) { rows.add(d("torsionReactor","mount"+b,parent,b+1,mount(b+1,b==0?3:5))); parent="mount"+b; }
            rows.add(d("differential","axle"+b,parent,mounts?1:b+1,Map.of("gearRatio",b==0?rp:rs,"diffType","open")));
            for (int w=0;w<2;w++) rows.add(d("shaft","wheel"+(b*2+w),"axle"+b,w+1,Map.of("wheelName","W"+(b*2+w))));
        }
        return rows;
    }
    static Map<String,Object> mount(int i,double ratio) {
        return Map.of("gearRatio",ratio,"torqueReactionNodes:",List.of("m"+i+"a","m"+i+"b","m"+i+"c"),
                "reactionAxisNodes:",List.of("m"+i+"a","m"+i+"b"));
    }
    static SoftBodyVehicle body() {
        var v=new SoftBodyVehicle(null);
        v.nodes.count=61; v.wheels.count=4;
        for (int w=0;w<4;w++) {
            int b=w*13;
            node(v,b,"s"+w+"a",0,w*4+2,0,3); node(v,b+1,"s"+w+"b",1,w*4+2,0,3);
            node(v,b+2,"s"+w+"c",0,w*4+3,0,3);
            node(v,b+3,"ax"+w+"a",0,w*4,0,1); node(v,b+4,"ax"+w+"b",1,w*4,0,1);
            for (int i=0;i<4;i++) {
                float y=i==0?1:i==1?-1:0, z=i==2?1:i==3?-1:0;
                node(v,b+5+i,"h"+w+i,.5f,w*4+y,z,w<2?1:2);
                node(v,b+9+i,"t"+w+i,.5f,w*4+2*y,2*z,10);
            }
            v.wheels.name[w]="W"+w; v.wheels.nameToIndex.put("W"+w,w);
            v.wheels.node1[w]=b+3; v.wheels.node2[w]=b+4; v.wheels.numRays[w]=2;
            v.wheels.wheelDir[w]=1; v.wheels.tireRadius[w]=2;
            int ring=w*WheelContainer.MAX_RAYS;
            v.wheels.hubInnerNodes[ring]=b+5; v.wheels.hubOuterNodes[ring]=b+6;
            v.wheels.hubInnerNodes[ring+1]=b+7; v.wheels.hubOuterNodes[ring+1]=b+8;
            v.wheels.tireInnerNodes[ring]=b+9; v.wheels.tireOuterNodes[ring]=b+10;
            v.wheels.tireInnerNodes[ring+1]=b+11; v.wheels.tireOuterNodes[ring+1]=b+12;
            v.wheels.setReactionNodes(w,b,b+1,b+2);
        }
        for (int i=0;i<3;i++) {
            int b=52+i*3;
            node(v,b,"m"+i+"a",0,18+i*2,0,3); node(v,b+1,"m"+i+"b",1,18+i*2,0,3);
            node(v,b+2,"m"+i+"c",0,19+i*2,0,3);
        }
        return v;
    }
    private static void node(SoftBodyVehicle v,int i,String name,float x,float y,float z,float mass) {
        v.nodes.nameToIndex.put(name,i); v.nodes.mass[i]=mass; v.nodes.posX[i]=x; v.nodes.posY[i]=y; v.nodes.posZ[i]=z;
    }
    static SoftBodyVehicle rig(Map<String,Object> p,boolean mounts,double rp,double rs) {
        var v=body(); v.powertrain.addSpecs(devices(p,mounts,rp,rs)); v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString()); return v;
    }
    static double torque(SoftBodyVehicle v,int w) { return LsdPowertrainRuntimeTest.moment(v,w*13+5,w*13+8); }
    static void speed(SoftBodyVehicle v,int w,double s) { LsdPowertrainRuntimeTest.speed(v,w,s); }
    static void integrate(SoftBodyVehicle v) { LsdPowertrainRuntimeTest.integrate(v,.01f); }
    static void clearForces(SoftBodyVehicle v) {
        java.util.Arrays.fill(v.nodes.forceX,0); java.util.Arrays.fill(v.nodes.forceY,0); java.util.Arrays.fill(v.nodes.forceZ,0);
    }
    @Test void zeroCommandLeavesPrimaryDriveAndSecondaryDisconnectedForEitherPrimaryPort() {
        for (int port:new int[]{1,2}) {
            var v=rig(Map.of("splitType","locked","lockTorque",10000,"defaultClutchRatio",0,"primaryOutputID",port),false,1,1);
            v.powertrain.requestShiftUp(); v.powertrain.engineState(0).angularVelocity=100;
            v.powertrain.solve(.01f);
            double input=4*v.powertrain.debugClutchTorque(); assertTrue(input>0);
            for (int w=0;w<4;w++) assertEquals(w/2==port-1?input/2:0,torque(v,w),1e-4);
        }
    }
    @Test void neutralOrReleasedMainClutchStillCouplesAxleAveragesWithoutLockingEachAxle() {
        for (boolean neutral:new boolean[]{true,false}) {
            var v=rig(Map.of("splitType","locked","lockTorque",10000),false,1,1);
            if (!neutral) v.powertrain.requestShiftUp(); v.powertrain.setControls(0,1);
            speed(v,0,12); speed(v,1,8); speed(v,2,1); speed(v,3,-1);
            v.powertrain.solve(.01f); assertEquals(0,v.powertrain.debugClutchTorque());
            assertEquals(12,v.wheels.getAngularVelocity(0),"force stage must not integrate hub velocities");
            integrate(v);
            assertEquals((v.wheels.getAngularVelocity(0)+v.wheels.getAngularVelocity(1))/2,
                    (v.wheels.getAngularVelocity(2)+v.wheels.getAngularVelocity(3))/2,1e-5);
            assertEquals(4,v.wheels.getAngularVelocity(0)-v.wheels.getAngularVelocity(1),1e-5);
            assertEquals(2,v.wheels.getAngularVelocity(2)-v.wheels.getAngularVelocity(3),1e-5);
        }
    }
    @Test void viscousCapacityAndUnequalSignedReductionsUseLocalCoordinates() {
        var v=rig(Map.of("splitType","viscous","viscousCoef",15,"viscousTorque",50),false,2,-1);
        speed(v,0,100); speed(v,1,100); v.powertrain.solve(.01f);
        assertEquals(-50,torque(v,0),1e-4); assertEquals(-50,torque(v,1),1e-4);
        assertEquals(-25,torque(v,2),1e-4); assertEquals(-25,torque(v,3),1e-4);
        assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-3);
    }
    @Test void jointEngineAndFourHubResponseMatchesOneForceIntegration() {
        for (boolean reverse:new boolean[]{true,false}) {
            var v=rig(Map.of("splitType","locked","lockTorque",100000),false,1,1);
            if (reverse) v.powertrain.requestShiftDown(); else v.powertrain.requestShiftUp();
            speed(v,2,20); speed(v,3,20);
            var engine=v.powertrain.engineState(0); engine.angularVelocity=0; engine.running=false;
            v.powertrain.solve(.01f);
            double tau=v.powertrain.debugClutchTorque(), r=reverse?-4:4;
            assertTrue(tau*r<0,"secondary must backdrive the primary and engine");
            assertEquals(r*tau,torque(v,0)+torque(v,1)+torque(v,2)+torque(v,3),1e-3);
            assertEquals(-.01f*tau,engine.angularVelocity,1e-5);
            double[] expected=new double[4];
            for (int w=0;w<4;w++) expected[w]=(w<2?0:20)+.01f*torque(v,w)/(w<2?4:8);
            integrate(v);
            for (int w=0;w<4;w++) assertEquals(expected[w],v.wheels.getAngularVelocity(w),1e-5);
            assertEquals(v.wheels.getAngularVelocity(0),v.wheels.getAngularVelocity(2),1e-5);
        }
    }
    @Test void rollingHubsRestartStalledEngineWithoutStarterInForwardAndReverseGear() {
        for (boolean reverse : new boolean[]{false, true}) {
            var v = rig(Map.of("splitType", "locked", "lockTorque", 100000), false, 1, 1);
            if (reverse) v.powertrain.requestShiftDown(); else v.powertrain.requestShiftUp();
            for (int w = 0; w < 4; w++) speed(v, w, reverse ? -30 : 30);
            var engine = v.powertrain.engineState(0);
            engine.angularVelocity = 0;
            engine.running = false;
            v.powertrain.setControls(.5f, 0, false);
            boolean fired = false;
            for (int i = 0; i < 100; i++) {
                clearForces(v);
                v.powertrain.solve(.01f);
                integrate(v);
                if (engine.combustionTorque > 0) { fired = true; break; }
            }
            assertTrue(fired, "Rolling hubs must restore combustion without a starter command");
            assertTrue(engine.running);
            assertTrue(engine.angularVelocity > 0);
            // Disconnect the wheels and check that subsequent pedal changes still work.
            v.powertrain.setControls(.8f, 1, false);
            clearForces(v);
            v.powertrain.solve(.01f);
            assertEquals(.8f, engine.actualThrottle, 1e-7);
        }
    }

    @Test void accumulatedHubForcesAreIncludedAndViscosityHasNoStaticHoldingState() {
        var v=rig(Map.of("splitType","viscous","viscousCoef",100,"viscousTorque",10000),false,1,1);
        v.wheels.applyDriveTorque(0,40); v.wheels.applyDriveTorque(1,40);
        v.powertrain.solve(.01f); assertTrue(torque(v,2)>0);
        integrate(v);
        double p=(v.wheels.getAngularVelocity(0)+v.wheels.getAngularVelocity(1))/2;
        double s=(v.wheels.getAngularVelocity(2)+v.wheels.getAngularVelocity(3))/2;
        double lambda=2*torque(v,2); assertEquals(100*(p-s),lambda,1e-4);
        clearForces(v); for(int w=0;w<4;w++) speed(v,w,5);
        v.powertrain.solve(.01f); for(int w=0;w<4;w++) assertEquals(0,torque(v,w),1e-4);
    }
    @Test void commandsClampResetToAuthoredDefaultAndNonfiniteCommandCommitsNothing() {
        var v=rig(Map.of("splitType","locked","lockTorque",50,"defaultClutchRatio",0),false,1,1);
        speed(v,0,100); speed(v,1,100);
        v.powertrain.setSplitClutchRatio(0,2); v.powertrain.solve(.01f); assertEquals(-25,torque(v,0),1e-4);
        clearForces(v); v.powertrain.setSplitClutchRatio(0,-1); v.powertrain.solve(.01f); assertEquals(0,torque(v,0));
        v.powertrain.setSplitClutchRatio(0,Double.NaN); double before=v.powertrain.engineState(0).angularVelocity;
        v.powertrain.solve(.01f); assertEquals(before,v.powertrain.engineState(0).angularVelocity);
        for (float f:v.nodes.forceY) assertEquals(0,f);
        v.powertrain.setSplitClutchRatio(0,1); v.powertrain.reset(); v.powertrain.solve(.01f); assertEquals(0,torque(v,0));
    }
    @Test void branchMountsCarryInputTorqueBeforeTheirOwnReductionAndUpstreamReturnsOnlyOnPrimary() {
        for (int port:new int[]{1,2}) for (boolean reverse:new boolean[]{true,false}) {
            var v=rig(Map.of("splitType","locked","lockTorque",50,"primaryOutputID",port),true,2,-1);
            assertEquals(3,v.powertrain.mountedReactionCount());
            if (reverse) v.powertrain.requestShiftDown(); else v.powertrain.requestShiftUp();
            speed(v,0,100); speed(v,1,100); v.powertrain.engineState(0).angularVelocity=100;
            v.powertrain.solve(.01f);
            double input=(reverse?-4:4)*v.powertrain.debugClutchTorque();
            assertEquals(-input/2,LsdPowertrainRuntimeTest.moment(v,52,54),1e-3);
            for (int b=0;b<2;b++) {
                double reduction=b==0?6:-5;
                double branchInput=(torque(v,2*b)+torque(v,2*b+1))/reduction;
                double returned=b==port-1?input/2:0;
                assertEquals(-branchInput+returned,LsdPowertrainRuntimeTest.moment(v,55+b*3,57+b*3),1e-3);
            }
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),1e-2);
        }
    }
    @Test void invalidHubInertiaStopsBeforeEngineOrForcesCommit() {
        var v=rig(Map.of("splitType","locked","lockTorque",50),false,1,1);
        for(int i=31;i<=34;i++) v.nodes.mass[i]=0;
        double before=v.powertrain.engineState(0).angularVelocity; v.powertrain.solve(.01f);
        assertEquals(before,v.powertrain.engineState(0).angularVelocity);
        for(float f:v.nodes.forceY) assertEquals(0,f);
    }
    @Test void realSoftBeamLoadReachesSecondaryWhileTireRemainsElastic() {
        for (double command:new double[]{0,1}) {
            var v=rig(Map.of("splitType","locked","lockTorque",10000,"defaultClutchRatio",command),false,1,1);
            var beams=v.normalBeams;
            beams.count=1; beams.node1[0]=5; beams.node2[0]=9;
            beams.restLength[0]=beams.baseRestLength[0]=1; beams.actuationRatio[0]=1;
            beams.spring[0]=1000; beams.deform[0]=beams.strength[0]=Float.MAX_VALUE;
            v.nodes.posZ[9]=.2f; v.solveInternalForces(.0005f,1);
            assertTrue(v.nodes.forceZ[9]<0,"tire must receive the opposite spoke load");
            double p=(v.wheels.getAngularVelocity(0)+v.wheels.getAngularVelocity(1))/2;
            double s=(v.wheels.getAngularVelocity(2)+v.wheels.getAngularVelocity(3))/2;
            if(command==0) assertEquals(0,s,1e-8);
            else { assertTrue(s>0,"secondary must receive primary tire/beam feedback"); assertEquals(p,s,1e-6); }
        }
    }
}
