// SPDX-License-Identifier: GPL-3.0-only
package me.mzy.tawami.simulation.physics.powertrain;
import org.junit.jupiter.api.Test;
import java.util.Random;
import static org.junit.jupiter.api.Assertions.*;
class ElasticCommandEnergyTest {
    @Test void engagementCoefficientChangesCannotCreateStoredEnergy() {
        var random=new Random(8802);
        for(int i=0;i<2000;i++) {
            double old=10000*random.nextDouble(), next=10000*random.nextDouble(), q=random.nextDouble()-.5;
            double changed=JointCouplingSolver.rebaseAngleForStiffness(q,old,next);
            assertTrue(.5*next*changed*changed<=.5*old*q*q+1e-9);
        }
        assertEquals(0,JointCouplingSolver.rebaseAngleForStiffness(1,0,5));
        assertEquals(0,JointCouplingSolver.rebaseAngleForStiffness(1,5,0));
        assertThrows(IllegalArgumentException.class,()->JointCouplingSolver.rebaseAngleForStiffness(1,Double.NaN,2));
    }
}
