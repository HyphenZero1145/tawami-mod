// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.assets.jbeam.powertrain.BaselinePowertrainParser;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.WheelContainer;
import org.junit.jupiter.api.Test;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import static org.junit.jupiter.api.Assertions.*;

/** Synthetic node rotors with tire nodes and separate reaction supports, without upstream assets. */
class LsdPowertrainRuntimeTest {
    static final float DT=.01f;
    static SoftBodyVehicle rig(String mode, Map<String,Object> parameters, double dl, double dr, boolean mounts) {
        var v=new SoftBodyVehicle(null);
        v.nodes.count=mounts?32:26; v.wheels.count=2;
        for (int w=0;w<2;w++) {
            int b=w*13;
            node(v,b,"s"+w+"a",0,w*4+2,0,3);
            node(v,b+1,"s"+w+"b",1,w*4+2,0,3);
            node(v,b+2,"s"+w+"c",0,w*4+3,0,3);
            node(v,b+3,"ax"+w+"a",0,w*4,0,1);
            node(v,b+4,"ax"+w+"b",1,w*4,0,1);
            for (int i=0;i<4;i++) {
                float y=i==0?1:i==1?-1:0, z=i==2?1:i==3?-1:0;
                node(v,b+5+i,"h"+w+i,.5f,w*4+y,z,w==0?1:2);
                node(v,b+9+i,"t"+w+i,.5f,w*4+2*y,2*z,10);
            }
            v.wheels.name[w]="W"+w; v.wheels.nameToIndex.put("W"+w,w);
            v.wheels.node1[w]=b+3; v.wheels.node2[w]=b+4;
            v.wheels.numRays[w]=2; v.wheels.wheelDir[w]=1; v.wheels.tireRadius[w]=2;
            int ring=w*WheelContainer.MAX_RAYS;
            v.wheels.hubInnerNodes[ring]=b+5; v.wheels.hubOuterNodes[ring]=b+6;
            v.wheels.hubInnerNodes[ring+1]=b+7; v.wheels.hubOuterNodes[ring+1]=b+8;
            v.wheels.tireInnerNodes[ring]=b+9; v.wheels.tireOuterNodes[ring]=b+10;
            v.wheels.tireInnerNodes[ring+1]=b+11; v.wheels.tireOuterNodes[ring+1]=b+12;
            v.wheels.setReactionNodes(w,b,b+1,b+2);
        }
        List<Object> table=new ArrayList<>(List.of(
                List.of("type","name","inputName","inputIndex"),
                List.of("combustionEngine","engine","dummy",0),
                List.of("frictionClutch","clutch","engine",1,Map.of("clutchTorque",200)),
                List.of("manualGearbox","box","clutch",1,Map.of("gearRatios",List.of(-2,0,2)))));
        String parent="box";
        if (mounts) {
            for (int i=0;i<2;i++) {
                int b=26+i*3;
                node(v,b,"m"+i+"a",0,10+i*2,0,3);
                node(v,b+1,"m"+i+"b",1,10+i*2,0,3);
                node(v,b+2,"m"+i+"c",0,11+i*2,0,3);
            }
            table.add(List.of("torsionReactor","before","box",1,mount(0)));
            parent="before";
        }
        var diff=new java.util.LinkedHashMap<String,Object>(parameters);
        diff.put("diffType",mode); diff.put("gearRatio",3);
        table.add(List.of("differential","diff",parent,1,diff));
        parent="diff";
        if (mounts) { table.add(List.of("torsionReactor","after","diff",1,mount(1))); parent="after"; }
        table.add(List.of("shaft","left",parent,1,Map.of("connectedWheel","W0","gearRatio",dl)));
        table.add(List.of("shaft","right","diff",2,Map.of("connectedWheel","W1","gearRatio",dr)));
        v.powertrain.addSpecs(BaselinePowertrainParser.parsePart(Map.of("powertrain",table,"engine",
                Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100)),Map.of()));
        v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        return v;
    }
    private static Map<String,Object> mount(int i) {
        return Map.of("torqueReactionNodes:",List.of("m"+i+"a","m"+i+"b","m"+i+"c"),
                "reactionAxisNodes:",List.of("m"+i+"a","m"+i+"b"));
    }
    private static void node(SoftBodyVehicle v,int i,String name,float x,float y,float z,float mass) {
        v.nodes.nameToIndex.put(name,i); v.nodes.mass[i]=mass;
        v.nodes.posX[i]=x; v.nodes.posY[i]=y; v.nodes.posZ[i]=z;
    }
    static void speed(SoftBodyVehicle v,int w,double speed) {
        for (int i=w*13+5;i<w*13+13;i++) {
            v.nodes.velY[i]=(float)(-v.nodes.posZ[i]*speed);
            v.nodes.velZ[i]=(float)((v.nodes.posY[i]-w*4)*speed);
        }
    }
    static void integrate(SoftBodyVehicle v,float dt) {
        for (int i=0;i<v.nodes.count;i++) {
            v.nodes.velX[i]+=dt*v.nodes.forceX[i]/v.nodes.mass[i];
            v.nodes.velY[i]+=dt*v.nodes.forceY[i]/v.nodes.mass[i];
            v.nodes.velZ[i]+=dt*v.nodes.forceZ[i]/v.nodes.mass[i];
        }
    }
    static double moment(SoftBodyVehicle v,int first,int last) {
        double sum=0;
        for (int i=first;i<=last;i++) sum+=v.nodes.posY[i]*v.nodes.forceZ[i]-v.nodes.posZ[i]*v.nodes.forceY[i];
        return sum;
    }
    @Test void zeroCoefficientsUseTheExactExistingOpenPathIncludingTireInertia() {
        var open=rig("open",Map.of(),1,1,false);
        var lsd=rig("lsd",Map.of("lsdPreload",0,"lsdLockCoef",0,"lsdRevLockCoef",0),1,1,false);
        open.powertrain.requestShiftUp(); lsd.powertrain.requestShiftUp();
        for (int step=0;step<8;step++) {
            for (var v:List.of(open,lsd)) { speed(v,0,3); speed(v,1,7); v.powertrain.solve(.0005f); }
            assertEquals(open.powertrain.debugClutchTorque(),lsd.powertrain.debugClutchTorque());
            assertEquals(open.powertrain.engineState(0).angularVelocity,lsd.powertrain.engineState(0).angularVelocity);
            assertArrayEquals(open.nodes.forceY,lsd.nodes.forceY); assertArrayEquals(open.nodes.forceZ,lsd.nodes.forceZ);
        }
    }
    @Test void neutralAndReleasedClutchRetainPreloadWithDifferentWheelInertias() {
        for (boolean neutral:new boolean[]{true,false}) {
            var v=rig("lsd",Map.of("lsdPreload",10000),1,1,false);
            if (!neutral) v.powertrain.requestShiftUp();
            v.powertrain.setControls(0,1); speed(v,0,10); speed(v,1,0);
            double momentum=4*10;
            v.powertrain.solve(DT);
            assertEquals(0,v.powertrain.debugClutchTorque());
            assertEquals(10,v.wheels.getAngularVelocity(0),"solver must not integrate velocities itself");
            integrate(v,DT);
            assertEquals(v.wheels.getAngularVelocity(0),v.wheels.getAngularVelocity(1),1e-5);
            assertEquals(momentum,4*v.wheels.getAngularVelocity(0)+8*v.wheels.getAngularVelocity(1),1e-4);
        }
    }
    @Test void hubResponseMatchesActualIntegrationWithHeavyTireAndOffsetMassCenter() {
        var v=rig("lsd",Map.of("lsdPreload",10),1,1,false);
        // Off-center hub mass changes its mass center; heavy tire inertia must not dilute hub response.
        v.nodes.mass[5]=3;
        assertTrue(v.wheels.getRotationalInertia(0)>10*v.wheels.getDriveRotationalInertia(0));
        v.wheels.applyDriveTorque(0,40);
        double predicted=v.wheels.predictDriveAngularVelocity(0,DT);
        integrate(v,DT);
        assertEquals(predicted,v.wheels.getAngularVelocity(0),1e-6);
        for (int i=9;i<=12;i++) assertEquals(0,v.nodes.velZ[i],"tire is not an instantaneous rigid constraint");
    }
    @Test void staticPairBalancesAccumulatedExternalTorquesBeforeIntegration() {
        var v=rig("lsd",Map.of("lsdPreload",200),1,1,false);
        speed(v,0,5); speed(v,1,5);
        v.wheels.applyDriveTorque(0,40); v.wheels.applyDriveTorque(1,-10);
        v.powertrain.solve(DT);
        assertEquals(10,moment(v,5,8),1e-4);
        assertEquals(20,moment(v,18,21),1e-4);
        integrate(v,DT);
        assertEquals(v.wheels.getAngularVelocity(0),v.wheels.getAngularVelocity(1),1e-5);
    }
    @Test void actualSoftBeamLoadFeedsTheLsdWhileTheTireRemainsElastic() {
        for (String mode:List.of("open","lsd")) {
            var v=rig(mode,Map.of("lsdPreload",1000),1,1,false);
            // A stretched spoke transfers a tangential tire load to the left hub.
            var beams=v.normalBeams;
            beams.count=1; beams.node1[0]=5; beams.node2[0]=9;
            beams.restLength[0]=beams.baseRestLength[0]=1; beams.actuationRatio[0]=1;
            beams.spring[0]=1000; beams.deform[0]=beams.strength[0]=Float.MAX_VALUE;
            v.nodes.posZ[9]=.2f;
            v.solveInternalForces(.0005f,1);
            assertTrue(v.nodes.forceZ[9]<0,"spoke must transmit force back to the tire");
            if (mode.equals("lsd")) {
                assertTrue(v.wheels.getAngularVelocity(1)>0,"LSD must transmit the spoke load to the other hub");
                assertEquals(v.wheels.getAngularVelocity(0),v.wheels.getAngularVelocity(1),1e-6);
            } else assertEquals(0,v.wheels.getAngularVelocity(1),1e-8);
        }
    }
    @Test void signedOutputRatiosAndCapacityAreMappedInCarrierCoordinates() {
        var v=rig("lsd",Map.of("lsdPreload",50),2,-1,false);
        speed(v,0,100); speed(v,1,0); v.powertrain.solve(DT);
        assertEquals(-100,moment(v,5,8),1e-4);
        assertEquals(-50,moment(v,18,21),1e-4);
        // Local transfer torque is zero-sum despite unequal raw wheel torques.
        assertEquals(0,moment(v,5,8)/2+moment(v,18,21)/-1,1e-4);
        for (int axis=0;axis<3;axis++) {
            double force=0, torque=0;
            for (int i=0;i<v.nodes.count;i++) {
                force+=axis==0?v.nodes.forceX[i]:axis==1?v.nodes.forceY[i]:v.nodes.forceZ[i];
                torque+=axis==0?v.nodes.posY[i]*v.nodes.forceZ[i]-v.nodes.posZ[i]*v.nodes.forceY[i]
                        :axis==1?v.nodes.posZ[i]*v.nodes.forceX[i]-v.nodes.posX[i]*v.nodes.forceZ[i]
                        :v.nodes.posX[i]*v.nodes.forceY[i]-v.nodes.posY[i]*v.nodes.forceX[i];
            }
            assertEquals(0,force,1e-4); assertEquals(0,torque,1e-4);
        }
    }
    @Test void downstreamReactorRoutesDifferentialTransferEvenInNeutral() {
        var v=rig("lsd",Map.of("lsdPreload",50),2,-1,true);
        assertEquals(2,v.powertrain.mountedReactionCount());
        speed(v,0,100); v.powertrain.solve(DT);
        assertEquals(0,moment(v,26,28),1e-4,"no main shaft torque in neutral");
        assertEquals(50,moment(v,29,31),1e-4,"left branch carries -lambda at its reactor input");
        assertEquals(0,moment(v,0,v.nodes.count-1),1e-4);
    }
    @Test void downstreamReactorIncludesFinalLsdTorqueAndExcludesItsOwnReduction() {
        for (boolean reverse:new boolean[]{true,false}) {
            var v=rig("lsd",Map.of("lsdPreload",50),2,-1,true);
            if (reverse) v.powertrain.requestShiftDown(); else v.powertrain.requestShiftUp();
            speed(v,0,100); v.powertrain.engineState(0).angularVelocity=200;
            v.powertrain.solve(DT);
            double input=(reverse?-2:2)*v.powertrain.debugClutchTorque();
            double leftInput=moment(v,5,8)/2;
            assertEquals(-input,moment(v,26,28),1e-3);
            assertEquals(-leftInput+input/2,moment(v,29,31),1e-3,
                    "branch mount also receives half of the upstream reactor's return moment");
            assertEquals(0,moment(v,0,v.nodes.count-1),1e-2);
        }
    }
    @Test void forwardAndReverseDriveAndCoastUseCarrierTorqueRatherThanEngineOrHalfShaftTorque() {
        for (boolean reverse:new boolean[]{false,true}) for (boolean coast:new boolean[]{false,true}) {
            var v=rig("lsd",Map.of("lsdLockCoef",.2,"lsdRevLockCoef",.05),1,1,false);
            if (reverse) v.powertrain.requestShiftDown(); else v.powertrain.requestShiftUp();
            double sign=reverse?-1:1;
            speed(v,0,sign*200); speed(v,1,sign*100);
            v.powertrain.engineState(0).angularVelocity=coast?100:2000;
            v.powertrain.solve(DT);
            double tc=(reverse?-6:6)*v.powertrain.debugClutchTorque();
            // Slip and main clutch are well inside their sliding branches here, so predictor=final tau.
            double c=(coast?.05:.2)*Math.abs(tc);
            assertTrue(c>1);
            assertEquals(tc/2-sign*c,moment(v,5,8),1e-3);
            assertEquals(tc/2+sign*c,moment(v,18,21),1e-3);
            assertEquals(0,moment(v,0,v.nodes.count-1),1e-3);
        }
    }
    @Test void engagedLsdMatchesJointVelocityResponseWithoutApplyingWheelImpulseTwice() {
        var v=rig("lsd",Map.of("lsdPreload",10000),1,1,false);
        v.powertrain.requestShiftUp(); v.powertrain.setControls(0,0);
        speed(v,0,10); speed(v,1,0);
        // Remove combustion and idle rescue from this conservation fixture.
        v.powertrain.engineState(0).angularVelocity=0; v.powertrain.engineState(0).running=false;
        v.powertrain.solve(DT);
        double tau=v.powertrain.debugClutchTorque();
        double tl=moment(v,5,8), tr=moment(v,18,21);
        assertEquals(6*tau,tl+tr,1e-3);
        assertEquals(-DT*tau,v.powertrain.engineState(0).angularVelocity,1e-5);
        assertEquals(10,v.wheels.getAngularVelocity(0));
        integrate(v,DT);
        assertEquals(10+DT*tl/4,v.wheels.getAngularVelocity(0),1e-5);
        assertEquals(DT*tr/8,v.wheels.getAngularVelocity(1),1e-5);
        assertEquals(v.wheels.getAngularVelocity(0),v.wheels.getAngularVelocity(1),1e-5);
    }
    @Test void invalidWheelInertiaStopsTheSubstepWithoutContaminatingOtherState() {
        var v=rig("lsd",Map.of("lsdPreload",100),1,1,false);
        for (int i=5;i<=8;i++) v.nodes.mass[i]=0;
        double before=v.powertrain.engineState(0).angularVelocity;
        v.powertrain.solve(DT);
        assertEquals(before,v.powertrain.engineState(0).angularVelocity);
        assertEquals(0,v.powertrain.debugClutchTorque());
        for (float f:v.nodes.forceY) assertEquals(0,f);
    }
}
