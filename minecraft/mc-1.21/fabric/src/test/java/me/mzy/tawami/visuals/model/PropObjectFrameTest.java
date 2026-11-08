package me.mzy.tawami.visuals.model;

import me.mzy.tawami.simulation.physics.PropContainer;
import me.mzy.tawami.simulation.physics.PropRuntime;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Final-vertex regressions: an object frame is distinct from its baked DAE scene frame. */
class PropObjectFrameTest {
    private static final float EPS = 3e-4f;
    // Original exact frame Q = Ry(atan2(5,12)) * Rx(atan2(3,4)).
    // The two Pythagorean triples give unit, mutually orthogonal columns and
    // determinant +1. This matrix is authored mathematics, not an observed pose
    // or an expectation obtained from PropRuntime / PropMeshBinder.
    private static final double[][] SYNTHETIC_OBJECT_FRAME = {
            {12.0/13, 3.0/13, 4.0/13},
            {0, 4.0/5, -3.0/5},
            {-5.0/13, 36.0/65, 48.0/65}
    };

    @Test
    void tiltedDiskNormalAndSignedRimTravelReachTheRealShader() {
        SoftBodyVehicle v = new SoftBodyVehicle(null);
        v.nodes.count = 3;
        v.nodes.baseX[1] = v.nodes.posX[1] = 1;
        v.nodes.baseY[2] = v.nodes.posY[2] = 1;
        prepare(v, "spin");
        v.props.rotationZ[0] = 1;
        bindTiltedDisk(v);
        // Geometry starts as origin, eX, and top=-eY. Inverting the baked
        // scene rotation must recover these independently authored coordinates.
        assertArrayEquals(new float[]{0,1,0}, v.flexbodies.vWeightX, EPS);
        assertArrayEquals(new float[]{0,0,-1}, v.flexbodies.vWeightY, EPS);
        assertArrayEquals(new float[]{0,0,0}, v.flexbodies.vWeightZ, EPS);
        for (int i=0;i<3;i++) assertEquals(1, v.flexbodies.vNormWeightZ[i], EPS);
        for (int angle : new int[]{0,30,-30}) {
            v.electrics.set("spin", angle);
            float[] result = render(v);
            float c=(float)Math.cos(Math.toRadians(angle));
            float s=(float)Math.sin(Math.toRadians(angle));
            // F=I, A=(x,z,-y), passive declared -Z rotates vectors by +angle.
            float[] expected = {0,0,0, 0,1,0, c,0,-s, 0,1,0, s,0,c, 0,1,0};
            subtractCenter(result);
            assertArrayEquals(expected,result,EPS,"actual disk, normal and rim at angle "+angle);
        }
    }

    @Test
    void syntheticHydroTravelMovesAsymmetricMarkersTowardTheCommandedSide() {
        for (float factor : new float[]{.2f,-.2f}) for (int command : new int[]{1,-1}) {
            SoftBodyVehicle v = new SoftBodyVehicle(null);
            v.nodes.count = 5;
            // A translated, skew, unequal-length reference triangle. If Q's
            // columns are a,b,c, the edges are 2a and .6a+1.75b. Their normal
            // is 3.5c, so orthogonalizing the attachment recovers Q analytically.
            float[] origin={.375f,-.625f,1.125f};
            setNode(v,0,origin[0],origin[1],origin[2]);
            setFrameNode(v,1,origin,2,0);
            setFrameNode(v,2,origin,.6,1.75);
            setNode(v,3,2.25f,-1.75f,.625f);
            setNode(v,4,3.25f,-1.75f,.625f);
            prepare(v,"steering");
            // The project attachment conversion A(x,y,z)=(x,z,-y) is Rx(-90).
            // This +90-degree object placement cancels A: F*A*Rx(90)=F=Q.
            v.props.baseRotationX[0]=90;
            v.props.rotationZ[0]=1;
            v.normalBeams.count=1;
            v.normalBeams.node1[0]=3; v.normalBeams.node2[0]=4;
            v.normalBeams.baseRestLength[0]=1;
            v.hydros.count=1; v.hydros.beamIndex[0]=0;
            var control=v.hydros.controls;
            control.count=1; control.inputFactor[0]=factor;
            control.inLimit[0]=.8f; control.outLimit[0]=1.2f;
            control.steeringWheelLock[0]=90;
            bindTiltedDisk(v,1.5f,.75f);
            // Supply measured linkage travel, rather than a steering angle:
            // +/- .1 of a .2 endpoint range is half lock. Reversing the linkage
            // factor reverses travel, so both arrangements request -command*45deg.
            v.electrics.set("steering_input",command);
            v.nodes.posX[4]=v.nodes.posX[3]+1+command*Math.signum(factor)*.1f;
            float[] result=render(v);
            assertArrayEquals(new float[]{.35f,.45f,.2f},
                    new float[]{result[0],result[1],result[2]},EPS,"authored scene origin in engine axes");
            float h=(float)Math.sqrt(.5);
            float[] expected=new float[18];
            for(int axis=0;axis<3;axis++) {
                double a=SYNTHETIC_OBJECT_FRAME[axis][0],b=SYNTHETIC_OBJECT_FRAME[axis][1];
                double normal=SYNTHETIC_OBJECT_FRAME[axis][2];
                // Standard planar rotation by -command*45deg sends (1.5,0)
                // to 1.5*h*(1,-command), and (0,-.75) to -.75*h*(command,1).
                expected[6+axis]=(float)(1.5*h*(a-command*b));
                expected[12+axis]=(float)(-.75*h*(command*a+b));
                for(int vertex=0;vertex<3;vertex++) expected[6*vertex+3+axis]=(float)normal;
            }
            subtractCenter(result);
            assertArrayEquals(expected,result,EPS,"analytic asymmetric disk, factor="+factor+", command="+command);
            // The synthetic driver looks along -c with up=-b, hence right=-a.
            // Dotting the top marker with -a gives command*.75/sqrt(2),
            // independent of the world's axes or the rest tilt.
            double driverRight=0;
            for(int axis=0;axis<3;axis++) driverRight-=SYNTHETIC_OBJECT_FRAME[axis][0]*result[12+axis];
            assertEquals(.75*h,command*driverRight,EPS,"signed top-marker travel");
        }
    }

    private static void setFrameNode(SoftBodyVehicle v,int node,float[] origin,double alongA,double alongB) {
        float[] point=origin.clone();
        for(int axis=0;axis<3;axis++) point[axis]+=(float)(alongA*SYNTHETIC_OBJECT_FRAME[axis][0]
                +alongB*SYNTHETIC_OBJECT_FRAME[axis][1]);
        setNode(v,node,point[0],point[1],point[2]);
    }

    private static void setNode(SoftBodyVehicle v,int node,float x,float y,float z) {
        v.nodes.baseX[node]=v.nodes.posX[node]=x;
        v.nodes.baseY[node]=v.nodes.posY[node]=y;
        v.nodes.baseZ[node]=v.nodes.posZ[node]=z;
    }

    private static void prepare(SoftBodyVehicle v,String function) {
        PropContainer p=v.props;
        p.count=1;p.refNode[0]=0;p.xNode[0]=1;p.yNode[0]=2;
        p.function[0]=function;p.min[0]=-1000;p.max[0]=1000;p.multiplier[0]=1;
        v.flexbodies.meshCount=1;v.flexbodies.meshName[0]="original_tilted_disk";
        v.flexbodies.allocateSkinningBuffers(3);
    }

    private static void bindTiltedDisk(SoftBodyVehicle v) {
        bindTiltedDisk(v,1,1);
    }

    private static void bindTiltedDisk(SoftBodyVehicle v,float rightRadius,float topRadius) {
        double c=Math.cos(Math.toRadians(70)),s=Math.sin(Math.toRadians(70));
        DaeMeshLoader.RawGeometry g=new DaeMeshLoader.RawGeometry();
        g.vertexCount=3;g.originX=.35f;g.originY=-.2f;g.originZ=.45f;
        g.axisXX=1;g.axisXY=g.axisXZ=0;
        g.axisYX=0;g.axisYY=(float)c;g.axisYZ=(float)-s;
        g.axisZX=0;g.axisZY=(float)s;g.axisZZ=(float)c;
        g.positions=new float[]{g.originX,g.originY,g.originZ,
                g.originX+rightRadius,g.originY,g.originZ,
                g.originX,g.originY-topRadius*(float)c,g.originZ+topRadius*(float)s};
        g.normals=new float[]{0,(float)s,(float)c,0,(float)s,(float)c,0,(float)s,(float)c};
        assertEquals(3,PropMeshBinder.bind(v.flexbodies,v,v.nodes,0,0,g,0));
    }

    private static float[] render(SoftBodyVehicle v) {
        int count=v.nodes.count;
        float[] x=new float[count+3],y=new float[count+3],z=new float[count+3];
        for(int i=0;i<count;i++) {x[i]=v.nodes.posX[i];y[i]=v.nodes.posY[i];z[i]=v.nodes.posZ[i];}
        PropRuntime.appendRenderNodes(v.props,v,x,y,z,count);
        float[] out=new float[18];
        float[] ax={x[count+1]-x[count],y[count+1]-y[count],z[count+1]-z[count]};
        float[] ay={x[count+2]-x[count],y[count+2]-y[count],z[count+2]-z[count]};
        float[] az={ax[1]*ay[2]-ax[2]*ay[1],ax[2]*ay[0]-ax[0]*ay[2],ax[0]*ay[1]-ax[1]*ay[0]};
        float len=(float)Math.sqrt(az[0]*az[0]+az[1]*az[1]+az[2]*az[2]);
        for(int k=0;k<3;k++) az[k]/=len;
        for(int i=0;i<3;i++) for(int k=0;k<3;k++) {
            out[6*i+k]=(k==0?x[count]:k==1?y[count]:z[count])
                    +ax[k]*v.flexbodies.vWeightX[i]+ay[k]*v.flexbodies.vWeightY[i]+az[k]*v.flexbodies.vWeightZ[i];
            out[6*i+3+k]=ax[k]*v.flexbodies.vNormWeightX[i]+ay[k]*v.flexbodies.vNormWeightY[i]+az[k]*v.flexbodies.vNormWeightZ[i];
        }
        if(Boolean.getBoolean("tawami.propGpu"))
            assertArrayEquals(out,PropGpuFeedbackTest.reconstruct(v.flexbodies,x,y,z,3),EPS,"real shader");
        return out;
    }

    private static void subtractCenter(float[] result) {
        float x=result[0],y=result[1],z=result[2];
        for(int i=0;i<3;i++) {result[6*i]-=x;result[6*i+1]-=y;result[6*i+2]-=z;}
    }
}
