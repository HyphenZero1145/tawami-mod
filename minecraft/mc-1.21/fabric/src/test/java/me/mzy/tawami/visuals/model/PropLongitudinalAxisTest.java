package me.mzy.tawami.visuals.model;

import me.mzy.tawami.simulation.physics.PropRuntime;
import me.mzy.tawami.simulation.physics.SoftBodyVehicle;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Endpoint acceptance, independent of the steering-wheel pose fixtures. */
class PropLongitudinalAxisTest {
    private static final float EPS=3e-4f;

    @Test
    void frontPivotedRodExtendsRearwardAndFollowsRigidVehicleMotion() {
        SoftBodyVehicle v=new SoftBodyVehicle(null);
        v.nodes.count=3;
        // Selected compatible-data coordinates, not copied mesh geometry.
        float[] x={-.1f,.1f,0}, y={.27f,.27f,.338f}, z={-1.37f,-1.37f,1.3f};
        setNodes(v,x,y,z);
        float[] pivot={.0000459757f,-1.277852f,.3223727f};
        prepare(v,pivot,new float[]{0,0,0, 0,2.28f,0, .03f,.4f,0},-88.7f,0,0);
        float[] baseline=render(v,x,y,z);
        float dx=baseline[3]-baseline[0],dy=baseline[4]-baseline[1],dz=baseline[5]-baseline[2];
        float rearX=x[0]-x[2],rearY=y[0]-y[2],rearZ=z[0]-z[2];
        float rearLength=(float)Math.sqrt(rearX*rearX+rearY*rearY+rearZ*rearZ);
        float rearward=(dx*rearX+dy*rearY+dz*rearZ)/rearLength;
        assertTrue(rearward>2.27f,"front-pivoted shaft must extend toward the rear joint, got "+rearward);
        assertEquals(2.28,Math.sqrt(dx*dx+dy*dy+dz*dz),EPS,"rotation preserves authored length");
        assertTrue(baseline[5]<0,"far end must reach the rear half, not protrude beyond the front pivot");
        // A rigid body yaw and translation must move both endpoints identically.
        float[] mx=new float[3],my=new float[3],mz=new float[3];
        for(int i=0;i<3;i++){mx[i]=z[i]+4;my[i]=y[i]-2;mz[i]=-x[i]+7;}
        float[] moved=render(v,mx,my,mz);
        for(int i=0;i<3;i++) {
            assertEquals(baseline[3*i+2]+4,moved[3*i],EPS);
            assertEquals(baseline[3*i+1]-2,moved[3*i+1],EPS);
            assertEquals(-baseline[3*i]+7,moved[3*i+2],EPS);
        }
    }

    @Test
    void asymmetricBaseAnglesApplyTheInverseMovingFrameInFullOrder() {
        SoftBodyVehicle v=new SoftBodyVehicle(null);
        v.nodes.count=3;
        float[] x={0,1,0},y={0,0,1},z={0,0,0};setNodes(v,x,y,z);
        float[] point={.31f,-.47f,1};
        prepare(v,new float[3],new float[]{0,0,0,point[0],point[1],point[2],0,1,0},23,-41,37);
        float[] result=render(v,x,y,z);
        // Inverse of Rx(-x) Rz(-z) Ry(+y): apply +X, +Z, -Y to vectors.
        double cx=Math.cos(Math.toRadians(23)),sx=Math.sin(Math.toRadians(23));
        double cz=Math.cos(Math.toRadians(37)),sz=Math.sin(Math.toRadians(37));
        double cy=Math.cos(Math.toRadians(41)),sy=Math.sin(Math.toRadians(41));
        double ax=point[0],ay=cx*point[1]-sx*point[2],az=sx*point[1]+cx*point[2];
        double bx=cz*ax-sz*ay,by=sz*ax+cz*ay,bz=az;
        double qx=cy*bx+sy*bz,qy=by,qz=-sy*bx+cy*bz;
        assertArrayEquals(new float[]{(float)qx,(float)qz,(float)-qy},
                new float[]{result[3],result[4],result[5]},EPS,"base inverse must include order, not just axis signs");
    }

    private static void setNodes(SoftBodyVehicle v,float[] x,float[] y,float[] z) {
        for(int i=0;i<3;i++) {
            v.nodes.baseX[i]=v.nodes.posX[i]=x[i];
            v.nodes.baseY[i]=v.nodes.posY[i]=y[i];
            v.nodes.baseZ[i]=v.nodes.posZ[i]=z[i];
        }
    }

    private static void prepare(SoftBodyVehicle v,float[] pivot,float[] points,float bx,float by,float bz) {
        var p=v.props;p.count=1;p.refNode[0]=0;p.xNode[0]=1;p.yNode[0]=2;
        p.function[0]="nop";p.multiplier[0]=1;p.baseRotationX[0]=bx;p.baseRotationY[0]=by;p.baseRotationZ[0]=bz;
        var f=v.flexbodies;f.meshCount=1;f.meshName[0]="original_asymmetric_rod";f.allocateSkinningBuffers(3);
        DaeMeshLoader.RawGeometry g=new DaeMeshLoader.RawGeometry();
        g.vertexCount=3;g.originX=pivot[0];g.originY=pivot[1];g.originZ=pivot[2];
        g.positions=points.clone();g.normals=new float[]{0,0,1,0,0,1,0,0,1};
        for(int i=0;i<3;i++){g.positions[3*i]+=pivot[0];g.positions[3*i+1]+=pivot[1];g.positions[3*i+2]+=pivot[2];}
        assertEquals(3,PropMeshBinder.bind(f,v,v.nodes,0,0,g,0));
    }

    private static float[] render(SoftBodyVehicle v,float[] px,float[] py,float[] pz) {
        float[] x=java.util.Arrays.copyOf(px,6),y=java.util.Arrays.copyOf(py,6),z=java.util.Arrays.copyOf(pz,6);
        PropRuntime.appendRenderNodes(v.props,v,x,y,z,3);
        var f=v.flexbodies;
        float[] a={x[4]-x[3],y[4]-y[3],z[4]-z[3]},b={x[5]-x[3],y[5]-y[3],z[5]-z[3]};
        float[] c={a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};
        float[] points=new float[9],feedback=new float[18];
        for(int i=0;i<3;i++)for(int k=0;k<3;k++) {
            points[3*i+k]=(k==0?x[3]:k==1?y[3]:z[3])+a[k]*f.vWeightX[i]+b[k]*f.vWeightY[i]+c[k]*f.vWeightZ[i];
            feedback[6*i+k]=points[3*i+k];
            feedback[6*i+3+k]=a[k]*f.vNormWeightX[i]+b[k]*f.vNormWeightY[i]+c[k]*f.vNormWeightZ[i];
        }
        if(Boolean.getBoolean("tawami.propGpu")) assertArrayEquals(feedback,PropGpuFeedbackTest.reconstruct(f,x,y,z,3),EPS);
        return points;
    }
}