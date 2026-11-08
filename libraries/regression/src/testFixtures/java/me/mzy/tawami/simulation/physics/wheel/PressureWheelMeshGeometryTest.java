/* SPDX-License-Identifier: GPL-3.0-only */
package me.mzy.tawami.simulation.physics.wheel;

import org.junit.jupiter.api.Test;

import java.util.HashMap;
import java.util.HashSet;
import java.util.Map;

import static me.mzy.tawami.simulation.physics.wheel.PressureWheelMesh.*;
import static org.junit.jupiter.api.Assertions.*;

/** Original geometry/metamorphic checks, independent of any preceding wheel implementation. */
class PressureWheelMeshGeometryTest {
    private static final Frame FRAME = new Frame(new Point(-.2,0,0), new Point(.2,0,0), new Point(0,1,0));
    private static Dimensions dimensions(int n) { return new Dimensions(n,.23,.4,.24,.19,-.037,true); }

    @Test void generatedSurfaceIsClosedWithConsistentWindingAcrossResolutions() {
        // Counts other than 16/20 exercise our mathematical extension, not measured game compatibility.
        for (int n : new int[]{4,6,8,10,12,16,20,32}) {
            Mesh mesh = generate(FRAME, dimensions(n), Options.NONE);
            Map<String,Integer> incidence = new HashMap<>(), direction = new HashMap<>();
            var uniqueFaces = new HashSet<Face>();
            double volume = 0;
            for (Face f : mesh.faces()) {
                assertTrue(uniqueFaces.add(f));
                Point a=mesh.vertices().get(f.first()).position();
                Point b=mesh.vertices().get(f.second()).position();
                Point c=mesh.vertices().get(f.third()).position();
                assertTrue(b.minus(a).cross(c.minus(a)).length() > 1e-8);
                volume += a.dot(b.cross(c))/6;
                int[] ids={f.first(),f.second(),f.third(),f.first()};
                for (int i=0;i<3;i++) {
                    int lo=Math.min(ids[i],ids[i+1]), hi=Math.max(ids[i],ids[i+1]);
                    String key=lo+":"+hi;
                    incidence.merge(key,1,Integer::sum);
                    direction.merge(key,ids[i]==lo ? 1 : -1,Integer::sum);
                }
            }
            assertTrue(volume>0, "Positive algebraic volume is a geometric sign convention only");
            assertEquals(0,mesh.vertices().size()-incidence.size()+mesh.faces().size());
            assertTrue(incidence.values().stream().allMatch(x->x==2));
            assertTrue(direction.values().stream().allMatch(x->x==0));
        }
    }

    private static Point rotate(Point p) {
        // Cyclic permutation is an exact proper rotation; translation is deliberately separate.
        return new Point(p.z(),p.x(),p.y());
    }

    @Test void geometryAndConnectivityCommuteWithRigidMotion() {
        Point translation=new Point(3,-2,8);
        var movedFrame=new Frame(rotate(FRAME.axleOne()).plus(translation),
                rotate(FRAME.axleTwo()).plus(translation),rotate(FRAME.radialReference()));
        var options=new Options(true,true,true,true,true,true);
        Mesh original=generate(FRAME,dimensions(20),options);
        Mesh moved=generate(movedFrame,dimensions(20),options);
        assertEquals(original.links(),moved.links());
        assertEquals(original.faces(),moved.faces());
        for (int i=0;i<original.vertices().size();i++) {
            Point expected=rotate(original.vertices().get(i).position()).plus(translation);
            assertTrue(expected.minus(moved.vertices().get(i).position()).length()<1e-12);
        }
    }

    @Test void unequalWidthsAndOffsetHaveIndependentGeometricMeaning() {
        Dimensions d=dimensions(12);
        Mesh mesh=generate(FRAME,d,Options.NONE);
        for (Vertex v:mesh.vertices()) {
            boolean hub=v.ring()<2;
            double expectedRadius=hub ? d.hubRadius() : d.tireRadius();
            double expectedWidth=hub ? d.hubWidth() : d.tireWidth();
            assertEquals(expectedRadius,Math.hypot(v.position().y(),v.position().z()),1e-12);
            assertEquals(d.offset()+((v.ring()&1)==0 ? -.5 : .5)*expectedWidth,v.position().x(),1e-12);
        }
    }

    @Test void hubOnlyHasNoTreadReferencesOrPressureSurfaceAndReturnsOwnedLists() {
        Mesh mesh=generate(FRAME,new Dimensions(10,.23,0,.24,0,0,false),
                new Options(true,true,true,true,true,true));
        assertTrue(mesh.faces().isEmpty());
        assertTrue(mesh.vertices().stream().allMatch(v->v.ring()<2));
        assertTrue(mesh.links().stream().allMatch(b->b.first()<20 && b.second()<20 && b.third()==null));
        assertThrows(UnsupportedOperationException.class,()->mesh.vertices().clear());
        assertThrows(UnsupportedOperationException.class,()->mesh.links().clear());
        assertThrows(UnsupportedOperationException.class,()->mesh.faces().clear());
    }

    @Test void stabilizerReferencesStayExternalAndThirdRolesAreExplicit() {
        Mesh mesh=generate(FRAME,dimensions(16),new Options(true,false,false,false,false,true));
        assertTrue(mesh.links().stream().filter(b->b.family()==Family.STABILIZER)
                .allMatch(b->b.second()==STABILIZER && mesh.vertices().get(b.first()).ring()==1));
        assertTrue(mesh.links().stream().filter(b->b.kind()==Kind.THREE_ROLE)
                .allMatch(b->b.third()!=null && b.first()!=b.second() && b.first()!=b.third() && b.second()!=b.third()));
        for (Link b:mesh.links()) {
            for (int id:new int[]{b.first(),b.second(),b.third()==null ? AXLE_ONE : b.third()})
                assertTrue(id==AXLE_ONE || id==AXLE_TWO || id==STABILIZER || (id>=0 && id<mesh.vertices().size()));
        }
    }

    @Test void invalidGeometryFailsBeforeReturningAPartialMesh() {
        assertThrows(IllegalArgumentException.class,()->new Point(Double.NaN,0,0));
        assertThrows(IllegalArgumentException.class,()->new Frame(new Point(0,0,0),new Point(0,0,0),new Point(0,1,0)));
        assertThrows(IllegalArgumentException.class,()->new Dimensions(5,.2,.4,.2,.2,0,true));
        assertThrows(IllegalArgumentException.class,()->new Dimensions(16,.4,.2,.2,.2,0,true));
        assertThrows(IllegalArgumentException.class,()->new Dimensions(16,.2,.4,.2,0,0,true));
        assertThrows(IllegalArgumentException.class,()->generate(new Frame(FRAME.axleOne(),FRAME.axleTwo(),new Point(1,0,0)),dimensions(16),Options.NONE));
    }
}
