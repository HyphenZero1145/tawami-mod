package me.mzy.tawami.assets.jbeam;

import me.mzy.tawami.simulation.physics.*;

import me.mzy.tawami.assets.jbeam.JBeamExpressionEvaluator;
import me.mzy.tawami.assets.jbeam.JBeamScalarFunctions;
import org.junit.jupiter.api.Test;

import java.util.Map;
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;

class JBeamScalarFunctionsTest {
    private static Object call(String name, Object... values) {
        return JBeamScalarFunctions.invoke(name, arguments(values));
    }

    private static JBeamScalarFunctions.Arguments arguments(Object[] values) {
        return new JBeamScalarFunctions.Arguments() {
            @Override public int size() { return values.length; }
            @Override public Object evaluate(int index) { return values[index]; }
        };
    }

    private static JBeamExpressionEvaluator.EvalException error(String name, Object... values) {
        return assertThrows(JBeamExpressionEvaluator.EvalException.class, () -> call(name, values));
    }

    @Test void documentedMathAndBoundaryPolicies() {
        assertEquals(-2.0, call("ceil", -2.3));
        assertEquals(-3.0, call("floor", -2.3));
        assertEquals(3.0, call("round", 2.5));
        assertEquals(-2.0, call("round", -2.5));
        assertEquals(0.5, call("frexp", 8.0));
        assertEquals(-3.0, call("modf", -3.75));
        assertEquals(Math.PI / 2, (double) call("atan2", 1.0, 0.0), 1e-12);
        assertEquals(-1.0, call("sign", -3.0));
        assertEquals(0.0, call("sign", 0.0));
        assertEquals(1.0, call("sign", 3.0));
        assertEquals(1.0, call("mod", -5.0, 3.0));
        assertEquals(-2.0, call("fmod", -5.0, 3.0));
    }

    @Test void smoothCurvesHaveBoundariesMidpointsAndMonotonicity() {
        for (String name : new String[] {"smoothstep", "smootherstep", "smootheststep"}) {
            assertEquals(0.0, call(name, -1.0));
            assertEquals(0.0, call(name, 0.0));
            assertEquals(0.5, (double) call(name, 0.5), 1e-12);
            assertEquals(1.0, call(name, 1.0));
            assertEquals(1.0, call(name, 2.0));
            double previous = -1.0;
            for (int i = 0; i <= 100; i++) {
                double current = (double) call(name, i / 100.0);
                assertTrue(current >= previous, name + " should be monotone");
                previous = current;
            }
        }
    }

    @Test void smoothminFollowsBoundedQuadraticPolicy() {
        assertEquals((double) call("smoothmin", 4.0, 2.0),
                (double) call("smoothmin", 2.0, 4.0), 1e-12);
        assertTrue((double) call("smoothmin", 4.0, 2.0, 3.0) <= 2.0);
        assertEquals(2.0, call("smoothmin", 4.0, 2.0, 1.0));
        assertEquals(1.75, call("smoothmin", 2.0, 2.0, 1.0));
        assertEquals(2.0, call("smoothmin", 4.0, 2.0, 0.0));
        assertEquals(1.75, call("smoothmin", 2.0, 2.0));
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, error("smoothmin", 1.0).status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR,
                error("smoothmin", 1.0, 2.0, Double.NaN).status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR,
                error("smoothmin", 1.0, 2.0, Double.POSITIVE_INFINITY).status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR,
                error("smoothmin", 1.0, 2.0, -1.0).status);
    }

    @Test void frexpNormalizesSubnormalsAndPreservesSign() {
        for (double value : new double[] {Double.MIN_VALUE, -Double.MIN_VALUE,
                Double.MIN_NORMAL, -Double.MIN_NORMAL, 8.0, -8.0}) {
            double mantissa = (double) call("frexp", value);
            assertTrue(Math.abs(mantissa) >= 0.5 && Math.abs(mantissa) < 1.0);
            assertEquals(Math.signum(value), Math.signum(mantissa));
        }
    }

    @Test void scalarHelpersAndUnsupportedBoundaryAreTyped() {
        assertEquals(4.0, call("clamp", 8.0, 0.0, 4.0));
        assertEquals(9.0, call("square", -3.0));
        assertEquals("yes", call("case", true, "yes", "no"));
        assertEquals(JBeamExpressionEvaluator.EvalStatus.UNSUPPORTED, error("vec3", 1.0, 2.0, 3.0).status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.UNSUPPORTED, error("include", "curve.csv").status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.UNSUPPORTED, error("notKnown").status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, error("concat", "scalar").status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.UNSUPPORTED, error("concat", Map.of()).status);
    }

    @Test void arityAndNumericDomainFailuresAreTypedEvaluationErrors() {
        for (String name : new String[] {"abs", "log", "log10", "atan2", "fmod", "mod", "pow", "clamp"}) {
            assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, error(name).status, name);
        }
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, error("log", 1.0, 2.0, 3.0).status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, error("log", 1.0, 2.0, 3.0, 4.0).status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, error("random", 1.0, 2.0, 3.0).status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, error("random", Double.NaN).status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, error("random", Double.NEGATIVE_INFINITY, 4.0).status);
        assertEquals(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, error("random", -Double.MAX_VALUE, Double.MAX_VALUE).status);
    }

    @Test void argumentsAreEvaluatedOnceAndEagerlyBeforeDispatch() {
        AtomicInteger count = new AtomicInteger();
        JBeamScalarFunctions.Arguments args = new JBeamScalarFunctions.Arguments() {
            @Override public int size() { return 3; }
            @Override public Object evaluate(int index) { count.incrementAndGet(); return index + 1.0; }
        };
        assertEquals(2.0, JBeamScalarFunctions.invoke("case", args));
        assertEquals(3, count.get());
    }

    @Test void printRendersNilAndNilLabelExplicitly() {
        assertNull(call("print", (Object) null));
        assertNull(call("print", (Object) null, null));
        assertEquals("nil", call("print", "nil"));
    }

    @Test void seededRandomIsRepeatableAndRangeBounded() {
        JBeamScalarFunctions.setRandomSeed(42);
        double first = (double) call("random", -2.0, 3.0);
        JBeamScalarFunctions.setRandomSeed(42);
        assertEquals(first, (double) call("random", -2.0, 3.0));
        assertTrue(first >= -2.0 && first < 3.0);
        double unit = (double) call("random");
        assertTrue(unit >= 0.0 && unit < 1.0);
    }
}
