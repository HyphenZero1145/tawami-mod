// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;

import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import me.mzy.tawami.simulation.physics.powertrain.BaselinePowertrainConfig.Device;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** Synthetic paired-branch dually layout and hydraulic coupling; no vehicle asset is copied. */
class CitybusHydraulicPowertrainTest {
    @Test void pureOpenTreesKeepTheirExistingFlattenedSupport() {
        var v=SplitPowertrainRuntimeTest.body();
        v.wheels.count=8;
        for(int i=4;i<8;i++){v.wheels.name[i]="W"+i;v.wheels.nameToIndex.put("W"+i,i);}
        var rows=new ArrayList<>(devices("open",false,false,1,1).subList(0,4));
        for(int i=0;i<7;i++)rows.add(new Device("differential","open"+i,i==0?"output":"open"+((i-1)/2),
                i==0?1:1+(i-1)%2,Map.of("diffType","open","gearRatio",1)));
        for(int i=0;i<8;i++)rows.add(new Device("shaft","wheel"+i,"open"+(3+i/2),1+i%2,Map.of("connectedWheel","W"+i)));
        var build=BaselinePowertrainCompiler.compile(rows,v.wheels);
        assertEquals(1,build.drives().size(),build.diagnostics().toString());
        assertEquals(8,build.drives().getFirst().wheels().size());
        assertNull(build.drives().getFirst().branchCarrier());
        for(var wheel:build.drives().getFirst().wheels())assertEquals(.125,wheel.share());
    }

    @Test void singleLockedBranchUsesItsLocalMapWithBothHydraulicAndDryMainCouplings() {
        for(boolean hydraulic:new boolean[]{false,true}) {
            var rows=devices("open",false,false,1,1);
            rows.set(6,new Device("differential","duallyR","carrier",2,Map.of("gearRatio",1,"diffType","open")));
            if(!hydraulic) {
                rows.set(1,new Device("frictionClutch","converter","engine",1,Map.of("clutchTorque",300)));
                rows.set(2,new Device("manualGearbox","box","converter",1,GEARS));
            }
            var v=rig("open",false,false,1,1,rows); var pt=v.powertrain;
            assertEquals(1,pt.differentialLockCount(0));
            pt.setEngineTorqueFactor(0,0);pt.engineState(0).angularVelocity=0;
            setSpeeds(v,30,-10,0,0);solve(v);
            assertEquals(-40,SplitPowertrainRuntimeTest.torque(v,0),1e-5);
            assertEquals(40,SplitPowertrainRuntimeTest.torque(v,1),1e-5);
            assertEquals(0,SplitPowertrainRuntimeTest.torque(v,2),1e-5);
            assertEquals(0,SplitPowertrainRuntimeTest.torque(v,3),1e-5);
            pt.setDifferentialLockRatio(0,"duallyL",0);solve(v);
            for(int w=0;w<4;w++)assertEquals(0,SplitPowertrainRuntimeTest.torque(v,w),1e-5);
            pt.selectGear(0,2);pt.engineState(0).angularVelocity=200;solve(v);
            for(int w=0;w<4;w++)assertTrue(SplitPowertrainRuntimeTest.torque(v,w)>0,"main drive lost wheel "+w);
        }
    }

    @Test void fiveChannelTorquesRecoverThreeIndependentLocksAndTheirEndStepLaws() {
        for(double[] initial:List.of(new double[]{30,5,15,-10},new double[]{10.0001,10,10.0001,10})) {
            var v=rig("locked",false,false,1,1);var pt=v.powertrain;
            pt.selectGear(0,2);pt.setConverterLockup(0,.55);pt.setEngineTorqueFactor(0,0);
            pt.engineState(0).angularVelocity=220;setSpeeds(v,initial);solve(v);
            double[] t=new double[4],end=new double[4];
            for(int w=0;w<4;w++){t[w]=SplitPowertrainRuntimeTest.torque(v,w);end[w]=v.wheels.predictDriveAngularVelocity(w,(float)DT);}
            double center=.5*(t[2]+t[3]-t[0]-t[1]),left=.5*(t[1]-t[0]),right=.5*(t[3]-t[2]);
            double base=.5*pt.debugActiveRatio()*pt.converterTurbineTorque(0);
            assertEquals(base-.5*center-left,t[0],1e-3);
            assertEquals(base-.5*center+left,t[1],1e-3);
            assertEquals(base+.5*center-right,t[2],1e-3);
            assertEquals(base+.5*center+right,t[3],1e-3);
            double[] transfer={center,left,right},limit={80,40,40};
            double[] slip={.5*(end[0]+end[1]-end[2]-end[3]),end[0]-end[1],end[2]-end[3]};
            for(int row=0;row<3;row++) {
                assertTrue(Math.abs(transfer[row])<=limit[row]+1e-3);
                assertTrue(transfer[row]*slip[row]>=-1e-3);
                if(Math.abs(transfer[row])<limit[row]-1e-3)assertEquals(0,slip[row],1e-5);
            }
        }
    }

    private static final double DT=.0005;
    private static final Map<String,Object> FLUID=OtherTransmissionPowertrainTest.FLUID;
    private static final Map<String,Object> GEARS=OtherTransmissionPowertrainTest.DIRECTIONS;

    private static List<Device> devices(String carrierMode,boolean compressor,boolean branchMount,
                                        double leftRatio,double rightRatio) {
        var rows=new ArrayList<Device>();
        rows.add(new Device("combustionEngine","engine","dummy",0,
                Map.of("inertia",1,"idleRPM",800,"maxRPM",6000,"torque",100,"numberOfOutputPorts",compressor?2:1)));
        rows.add(new Device("torqueConverter","converter","engine",1,FLUID));
        rows.add(new Device("automaticGearbox","box","converter",1,GEARS));
        rows.add(new Device("shaft","output","box",1,Map.of("gearRatio",2)));
        var carrier=new java.util.LinkedHashMap<String,Object>(); carrier.put("gearRatio",1); carrier.put("diffType",carrierMode);
        if("locked".equals(carrierMode))carrier.put("lockTorque",80.0);
        rows.add(new Device("differential","carrier","output",1,carrier));
        rows.add(new Device("differential","duallyL","carrier",1,
                Map.of("gearRatio",1,"diffType","dually","lockTorque",40)));
        rows.add(new Device("differential","duallyR","carrier",2,
                Map.of("gearRatio",1,"diffType","dually","lockTorque",40)));
        if(branchMount) {
            rows.add(new Device("torsionReactor","mountL","duallyL",1,Map.of("gearRatio",1,
                    "torqueReactionNodes:",List.of("m0a","m0b","m0c"),
                    "reactionAxisNodes:",List.of("m0a","m0b"))));
            rows.add(new Device("shaft","wheel0","mountL",1,Map.of("connectedWheel","W0","gearRatio",leftRatio)));
        } else rows.add(new Device("shaft","wheel0","duallyL",1,Map.of("connectedWheel","W0","gearRatio",leftRatio)));
        rows.add(new Device("shaft","wheel1","duallyL",2,Map.of("connectedWheel","W1","gearRatio",rightRatio)));
        rows.add(new Device("shaft","wheel2","duallyR",1,Map.of("connectedWheel","W2","gearRatio",leftRatio)));
        rows.add(new Device("shaft","wheel3","duallyR",2,Map.of("connectedWheel","W3","gearRatio",rightRatio)));
        if(compressor)rows.add(new Device("compressor","airCompressor","engine",2,
                Map.of("energyStorage","airTank","pumpDisplacement",.00045,"diagnosticTag","retained")));
        return rows;
    }

    private static SoftBodyVehicle rig(String carrierMode,boolean compressor,boolean mount,double left,double right,List<Device> rows) {
        var v=SplitPowertrainRuntimeTest.body();
        v.powertrain.addSpecs(rows==null?devices(carrierMode,compressor,mount,left,right):rows);
        v.powertrain.finalizeSetup();
        assertEquals(1,v.powertrain.driveCount(),v.powertrain.configurationDiagnostics().toString());
        return v;
    }
    private static SoftBodyVehicle rig(String carrierMode,boolean compressor,boolean mount,double left,double right) {
        return rig(carrierMode,compressor,mount,left,right,null);
    }
    static SoftBodyVehicle allocationRig() { return rig("open",false,false,1,1); }
    private static double energy(SoftBodyVehicle v) {
        double e=.5*1.1*Math.pow(v.powertrain.engineAngularVelocity(0),2);
        for(int i=0;i<4;i++)e+=.5*v.wheels.getDriveRotationalInertia(i)*Math.pow(v.wheels.getAngularVelocity(i),2);
        return e;
    }
    private static void setSpeeds(SoftBodyVehicle v,double... speeds) {
        for(int i=0;i<4;i++)SplitPowertrainRuntimeTest.speed(v,i,speeds[i]);
    }
    private static void solve(SoftBodyVehicle v) {
        SplitPowertrainRuntimeTest.clearForces(v); v.powertrain.solve((float)DT);
    }

    @Test void openBranchCarrierAndDuallyLinksAreTopologyRolesAndCompressorIsAnIsolatedRetainedAttachment() {
        var rows=devices("open",true,false,1,1); var body=SplitPowertrainRuntimeTest.body();
        var build=BaselinePowertrainCompiler.compile(rows,body.wheels);
        assertEquals(1,build.drives().size(),build.diagnostics().toString());
        var drive=build.drives().getFirst();
        assertNotNull(drive.branchCarrier()); assertNull(drive.center()); assertNull(drive.lsd());
        assertEquals(2,drive.axles().size());
        assertEquals(List.of("duallyL","duallyR"),drive.axles().stream().map(a->a.device().name()).toList());
        for(int i=0;i<4;i++)assertEquals(.25,drive.wheels().get(i).share(),0);
        assertTrue(build.diagnostics().stream().anyMatch(s->s.contains("compressor load")&&s.contains("pneumatic brakes")),build.diagnostics().toString());
        assertTrue(build.diagnostics().stream().anyMatch(s->s.contains("diagnosticTag")),build.diagnostics().toString());
        var v=rig("open",true,false,1,1);
        assertTrue(v.powertrain.inputDevices().stream().anyMatch(d->d.name().equals("airCompressor")));
        assertEquals(2,v.powertrain.inputDevices().stream().filter(d->d.name().equals("engine")).findFirst().orElseThrow()
                .parameters().get("numberOfOutputPorts"));
    }

    @Test void invalidCompressorPortMultiplicityAndChildrenStillRejectTheDrive() {
        for(int mutation=0;mutation<3;mutation++) {
            var rows=devices("open",true,false,1,1);
            if(mutation==0)rows.set(rows.size()-1,new Device("compressor","airCompressor","engine",1,
                    Map.of("energyStorage","airTank","pumpDisplacement",.00045)));
            if(mutation==1)rows.add(new Device("compressor","secondCompressor","engine",2,
                    Map.of("energyStorage","airTank","pumpDisplacement",.00045)));
            if(mutation==2)rows.add(new Device("shaft","unknownCompressorOutput","airCompressor",1,
                    Map.of("gearRatio",1)));
            var build=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels);
            assertTrue(build.drives().isEmpty(),"mutation="+mutation+" "+build.diagnostics());
            assertTrue(build.diagnostics().stream().anyMatch(s->s.contains("compressor attachment")||s.contains("port 1")||s.contains("requires exactly one")),build.diagnostics().toString());
        }
        var unknown=devices("open",false,false,1,1); unknown.add(new Device("unknownAccessory","mystery","engine",2,Map.of()));
        assertTrue(BaselinePowertrainCompiler.compile(unknown,SplitPowertrainRuntimeTest.body().wheels).drives().isEmpty());
    }

    @Test void hydraulicFourAndFiveChannelLayoutsTransmitForwardReverseAndKeepDuallySlipPassive() {
        for(String carrierMode:List.of("open","locked"))for(int gearIndex:new int[]{2,0}) {
            var v=rig(carrierMode,false,false,1,1);
            var pt=v.powertrain; pt.selectGear(0,gearIndex); pt.setConverterLockup(0,.55);
            pt.setEngineTorqueFactor(0,0); pt.engineState(0).angularVelocity=220;
            setSpeeds(v,30,5,15,-10);
            var build=BaselinePowertrainCompiler.compile(pt.inputDevices(),v.wheels); var drive=build.drives().getFirst();
            if("locked".equals(carrierMode)) {
                assertEquals(3,pt.differentialLockCount(0));
                assertEquals(List.of("carrier","duallyL","duallyR"),List.of(pt.differentialLockName(0,0),pt.differentialLockName(0,1),pt.differentialLockName(0,2)));
            } else assertEquals(2,pt.differentialLockCount(0));
            double startEnergy=energy(v); solve(v);
            assertNotEquals(0,pt.converterTurbineTorque(0));
            assertNotEquals(0,pt.converterLockupTorque(0));
            double totalWheelMoment=0; for(int w=0;w<4;w++)totalWheelMoment+=SplitPowertrainRuntimeTest.torque(v,w);
            assertEquals(Math.signum(pt.debugActiveRatio()),Math.signum(totalWheelMoment));
            double gear=pt.debugActiveRatio(),turbine=pt.converterTurbineTorque(0);
            if("open".equals(carrierMode))for(int branch=0;branch<2;branch++) {
                int l=branch*2,r=l+1; var left=drive.wheels().get(l); var right=drive.wheels().get(r);
                double mainLeft=gear*left.ratio()*left.share()*turbine;
                double mainRight=gear*right.ratio()*right.share()*turbine;
                double lambda=mainLeft-SplitPowertrainRuntimeTest.torque(v,l);
                double lambdaR=SplitPowertrainRuntimeTest.torque(v,r)-mainRight;
                assertEquals(lambda,lambdaR,2e-2,"the same local lock transfer must return through opposite signs");
            }
            for(int i=0;i<v.nodes.count;i++)if(v.nodes.mass[i]>0) {
                float scale=(float)DT/v.nodes.mass[i];
                v.nodes.velX[i]+=v.nodes.forceX[i]*scale; v.nodes.velY[i]+=v.nodes.forceY[i]*scale; v.nodes.velZ[i]+=v.nodes.forceZ[i]*scale;
            }
            assertTrue(energy(v)<=startEnergy+1e-2,"passive hydraulic/lock network energy");
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),.08);
        }
    }

    @Test void duallyBranchReactionUsesTheSameLocalTransposeAndRemainsBalancedWithNegativeRatio() {
        var v=rig("open",false,true,-2,1); var pt=v.powertrain;
        for(int gear:new int[]{2,3}) {
            SplitPowertrainRuntimeTest.clearForces(v);
            pt.selectGear(0,gear); pt.setConverterLockup(0,.4); pt.engineState(0).angularVelocity=200;
            pt.setEngineTorqueFactor(0,0); setSpeeds(v,40,-10,15,-5); pt.solve((float)DT);
            double wheelMoment=SplitPowertrainRuntimeTest.torque(v,0);
            assertEquals(wheelMoment/2,LsdPowertrainRuntimeTest.moment(v,52,54),Math.max(.03,Math.abs(wheelMoment)*1e-4),
                    "negative downstream ratio must use one transposed input reaction; gear="+gear);
            assertEquals(0,LsdPowertrainRuntimeTest.moment(v,0,v.nodes.count-1),.08);
            assertNotEquals(0,v.nodes.forceX[52]+v.nodes.forceY[52]+v.nodes.forceZ[52]);
        }
    }

    @Test void converterNetworkSupportsBackdriveAndNeutralDuallyDissipation() {
        var backdrive=rig("open",false,false,1,1); var pt=backdrive.powertrain;
        pt.selectGear(0,2); pt.setConverterLockup(0,.5); pt.engineState(0).angularVelocity=0;
        pt.setEngineTorqueFactor(0,0); setSpeeds(backdrive,90,80,70,60); solve(backdrive);
        assertTrue(pt.transmittedTorque(0)<0,"rolling hubs must impose a negative pump load while backdriving");
        assertTrue(pt.engineState(0).angularVelocity>0,"backdrive must accelerate the stationary engine");
        double wheelMoment=0; for(int i=0;i<4;i++)wheelMoment+=SplitPowertrainRuntimeTest.torque(backdrive,i);
        assertTrue(wheelMoment<0,"the wheel network must receive the corresponding resisting moment");

        var neutral=rig("open",false,false,1,1); var npt=neutral.powertrain;
        npt.selectGear(0,1); npt.setEngineTorqueFactor(0,0); npt.engineState(0).angularVelocity=0;
        setSpeeds(neutral,30,-10,0,0);
        double before=0; for(int i=0;i<4;i++)before+=.5*neutral.wheels.getDriveRotationalInertia(i)*Math.pow(neutral.wheels.getAngularVelocity(i),2);
        solve(neutral);
        double solvedTorque=0; for(int i=0;i<4;i++)solvedTorque+=Math.abs(SplitPowertrainRuntimeTest.torque(neutral,i));
        assertTrue(solvedTorque>1,"neutral local locks must still couple the wheels");
        for(int i=0;i<neutral.nodes.count;i++)if(neutral.nodes.mass[i]>0) {
            float scale=(float)DT/neutral.nodes.mass[i];
            neutral.nodes.velX[i]+=neutral.nodes.forceX[i]*scale; neutral.nodes.velY[i]+=neutral.nodes.forceY[i]*scale; neutral.nodes.velZ[i]+=neutral.nodes.forceZ[i]*scale;
        }
        double after=0; for(int i=0;i<4;i++)after+=.5*neutral.wheels.getDriveRotationalInertia(i)*Math.pow(neutral.wheels.getAngularVelocity(i),2);
        assertTrue(after<before,"passive neutral lock slip must dissipate wheel rotational energy");
    }

    @Test void fiveChannelFluidWithMainLsdIsAccuratelyRejected() {
        var rows=devices("lsd",false,false,1,1);
        rows.set(4,new Device("differential","carrier","output",1,
                Map.of("gearRatio",1,"diffType","lsd","lsdPreload",20,"lsdLockCoef",.2)));
        var build=BaselinePowertrainCompiler.compile(rows,SplitPowertrainRuntimeTest.body().wheels);
        assertTrue(build.drives().isEmpty());
        assertTrue(build.diagnostics().stream().anyMatch(s->s.contains("central LSD is not integrated")),build.diagnostics().toString());
    }

    @Test void invalidHubResponseDoesNotCommitAndTheSameHydraulicNetworkRecovers() {
        var v=rig("open",false,false,1,1); var pt=v.powertrain;
        pt.selectGear(0,2); pt.engineState(0).angularVelocity=180; pt.setEngineTorqueFactor(0,0); setSpeeds(v,20,8,5,-3);
        int[] hubs={5,6,7,8}; float[] mass=new float[hubs.length];
        for(int i=0;i<hubs.length;i++){mass[i]=v.nodes.mass[hubs[i]];v.nodes.mass[hubs[i]]=0;}
        double omega=pt.engineState(0).angularVelocity; SplitPowertrainRuntimeTest.clearForces(v); solve(v);
        assertEquals(omega,pt.engineState(0).angularVelocity,0); assertEquals(0,pt.transmittedTorque(0));
        assertEquals(0,pt.converterTurbineTorque(0));
        for(int i=0;i<v.nodes.count;i++)assertEquals(0,v.nodes.forceX[i]+v.nodes.forceY[i]+v.nodes.forceZ[i],0,"failed solve force node="+i);
        for(int i=0;i<hubs.length;i++)v.nodes.mass[hubs[i]]=mass[i]; solve(v);
        var reference=rig("open",false,false,1,1); reference.powertrain.selectGear(0,2);
        reference.powertrain.engineState(0).angularVelocity=180; reference.powertrain.setEngineTorqueFactor(0,0); setSpeeds(reference,20,8,5,-3); solve(reference);
        assertTrue(Double.isFinite(pt.transmittedTorque(0)));
        assertEquals(reference.powertrain.engineState(0).angularVelocity,pt.engineState(0).angularVelocity,1e-10);
        assertEquals(reference.powertrain.transmittedTorque(0),pt.transmittedTorque(0),1e-5);
        for(int i=0;i<4;i++)assertEquals(SplitPowertrainRuntimeTest.torque(reference,i),SplitPowertrainRuntimeTest.torque(v,i),1e-4);
    }

    @Test void deviceRowOrderDoesNotChangeHydraulicDryBranchTransfer() {
        var base=devices("open",true,false,1,1);
        var a=rig("open",true,false,1,1,base);
        var reversed=new ArrayList<>(base); Collections.reverse(reversed);
        var b=rig("open",true,false,1,1,reversed);
        for(var v:List.of(a,b)) { v.powertrain.selectGear(0,2); v.powertrain.setConverterLockup(0,.3); v.powertrain.engineState(0).angularVelocity=170; v.powertrain.setEngineTorqueFactor(0,0); setSpeeds(v,24,5,11,-7); solve(v); }
        for(int i=0;i<4;i++)assertEquals(SplitPowertrainRuntimeTest.torque(a,i),SplitPowertrainRuntimeTest.torque(b,i),1e-4);
    }
}
