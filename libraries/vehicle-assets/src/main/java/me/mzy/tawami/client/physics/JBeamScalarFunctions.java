package me.mzy.tawami.client.physics;

import java.util.Random;

/** Scalar-only JBeam builtins. Table values and external files are outside this value model. */
final class JBeamScalarFunctions {
    interface Arguments {
        int size();
        Object evaluate(int index) throws JBeamExpressionEvaluator.EvalException;
    }

    private static final Random RANDOM = new Random();

    private JBeamScalarFunctions() {}

    static synchronized void setRandomSeed(long seed) {
        RANDOM.setSeed(seed);
    }

    static Object invoke(String name, Arguments arguments) throws JBeamExpressionEvaluator.EvalException {
        Object[] values = new Object[arguments.size()];
        for (int i = 0; i < values.length; i++) {
            values[i] = arguments.evaluate(i);
        }
        Arguments args = new Arguments() {
            @Override public int size() { return values.length; }
            @Override public Object evaluate(int index) { return values[index]; }
        };

        return switch (name) {
            case "huge" -> noArgs(name, args, Double.POSITIVE_INFINITY);
            case "pi" -> noArgs(name, args, Math.PI);
            case "abs" -> Math.abs(one(name, args));
            case "ceil" -> Math.ceil(one(name, args));
            case "floor" -> Math.floor(one(name, args));
            case "sqrt" -> Math.sqrt(one(name, args));
            case "sin" -> Math.sin(one(name, args));
            case "cos" -> Math.cos(one(name, args));
            case "tan" -> Math.tan(one(name, args));
            case "asin" -> Math.asin(one(name, args));
            case "acos" -> Math.acos(one(name, args));
            case "atan" -> Math.atan(one(name, args));
            case "atan2" -> Math.atan2(two(name, args, 0), two(name, args, 1));
            case "sinh" -> Math.sinh(one(name, args));
            case "cosh" -> Math.cosh(one(name, args));
            case "tanh" -> Math.tanh(one(name, args));
            case "exp" -> Math.exp(one(name, args));
            case "log" -> logarithm(args);
            case "log10" -> Math.log10(one(name, args));
            case "deg" -> Math.toDegrees(one(name, args));
            case "rad" -> Math.toRadians(one(name, args));
            case "fmod" -> javaRemainder(two(name, args, 0), two(name, args, 1));
            case "mod" -> luaModulo(two(name, args, 0), two(name, args, 1));
            case "pow" -> Math.pow(two(name, args, 0), two(name, args, 1));
            case "ldexp" -> ldexp(args);
            case "frexp" -> frexp(one(name, args));
            case "modf" -> integralPart(one(name, args));
            case "max" -> extrema(name, args, true);
            case "min" -> extrema(name, args, false);
            case "round" -> round(one(name, args));
            case "square" -> square(one(name, args));
            case "sign" -> Math.signum(one(name, args));
            case "clamp" -> clamp(args);
            case "smoothstep" -> smoothstep(one(name, args));
            case "smootherstep" -> smootherstep(one(name, args));
            case "smootheststep" -> smootheststep(one(name, args));
            case "smoothmin" -> smoothmin(args);
            case "case" -> caseValue(args);
            case "print" -> print(args);
            case "random" -> random(args);
            case "randomseed" -> randomSeed(args);
            case "vec3", "quat", "include" -> throw unsupported(name, "requires table or external-file support");
            case "concat" -> throw concatError(args);
            default -> throw unsupported(name, "unknown function");
        };
    }

    private static Object noArgs(String name, Arguments args, Object value) {
        requireCount(name, args, 0);
        return value;
    }

    private static double one(String name, Arguments args) {
        requireCount(name, args, 1);
        return number(args, 0);
    }

    private static double two(String name, Arguments args, int index) {
        requireCount(name, args, 2);
        return number(args, index);
    }

    private static void requireCount(String name, Arguments args, int count) {
        if (args.size() != count) {
            throw evalError(name + " expects " + count + " argument(s), got " + args.size());
        }
    }

    private static double number(Arguments args, int index) {
        return JBeamExpressionEvaluator.asNumber(value(args, index));
    }

    private static Object value(Arguments args, int index) {
        try {
            return args.evaluate(index);
        } catch (JBeamExpressionEvaluator.EvalException e) {
            throw e;
        }
    }

    private static double logarithm(Arguments args) {
        if (args.size() == 1) return Math.log(number(args, 0));
        requireCount("log", args, 2);
        return Math.log(number(args, 0)) / Math.log(number(args, 1));
    }

    private static double ldexp(Arguments args) {
        requireCount("ldexp", args, 2);
        double exponent = number(args, 1);
        if (!Double.isFinite(exponent) || exponent != Math.rint(exponent)) {
            throw evalError("ldexp exponent must be a finite integer");
        }
        int boundedExponent = (int) Math.max(Integer.MIN_VALUE, Math.min(Integer.MAX_VALUE, exponent));
        return Math.scalb(number(args, 0), boundedExponent);
    }

    /** First Lua frexp result; scaling by the binary exponent handles subnormal inputs too. */
    private static double frexp(double value) {
        if (value == 0.0 || !Double.isFinite(value)) return value;
        double normalizedInput = value;
        if (Math.abs(value) < Double.MIN_NORMAL) normalizedInput = Math.scalb(value, 54);
        int normalizedExponent = Math.getExponent(normalizedInput) + 1;
        return Math.scalb(normalizedInput, -normalizedExponent);
    }

    private static double integralPart(double value) {
        return value < 0 ? Math.ceil(value) : Math.floor(value);
    }

    private static double extrema(String name, Arguments args, boolean maximum) {
        if (args.size() == 0) throw evalError(name + " expects at least one argument");
        double result = number(args, 0);
        for (int i = 1; i < args.size(); i++) {
            double candidate = number(args, i);
            result = maximum ? Math.max(result, candidate) : Math.min(result, candidate);
        }
        return result;
    }

    private static double round(double value) {
        return Math.floor(value + 0.5);
    }

    private static double square(double value) {
        return value * value;
    }

    private static double clamp(Arguments args) {
        requireCount("clamp", args, 3);
        double value = number(args, 0);
        double low = number(args, 1);
        double high = number(args, 2);
        if (low > high) throw evalError("clamp lower bound exceeds upper bound");
        return Math.max(low, Math.min(high, value));
    }

    private static double unit(double value) {
        return Math.max(0.0, Math.min(1.0, value));
    }

    private static double smoothstep(double value) {
        double x = unit(value);
        return x * x * (3.0 - 2.0 * x);
    }

    private static double smootherstep(double value) {
        double x = unit(value);
        return x * x * x * (x * (6.0 * x - 15.0) + 10.0);
    }

    /** Seventh-degree smoothstep satisfying zero endpoint derivatives through order three. */
    private static double smootheststep(double value) {
        double x = unit(value);
        double x2 = x * x;
        double x4 = x2 * x2;
        return x4 * (35.0 + x * (-84.0 + x * (70.0 - 20.0 * x)));
    }

    /** Project smooth minimum from minimizing a bounded quadratic blend. */
    private static double smoothmin(Arguments args) {
        if (args.size() != 2 && args.size() != 3) {
            throw evalError("smoothmin expects two or three arguments");
        }
        double a = number(args, 0);
        double b = number(args, 1);
        double width = args.size() == 3 ? number(args, 2) : 1.0;
        if (!Double.isFinite(a) || !Double.isFinite(b) || !Double.isFinite(width) || width < 0.0) {
            throw evalError("smoothmin requires finite values and a nonnegative width");
        }
        if (width == 0.0) return Math.min(a, b);

        double weight;
        if (a > b && a - b >= width) {
            weight = 0.0;
        } else if (b > a && b - a >= width) {
            weight = 1.0;
        } else {
            // In this branch |a-b| < width, so the difference cannot overflow.
            weight = 0.5 + 0.5 * ((b - a) / width);
        }
        double blend = Math.fma(weight, a, (1.0 - weight) * b);
        double correction = width * weight * (1.0 - weight);
        double result = blend - correction;
        if (!Double.isFinite(result)) throw evalError("smoothmin result is outside the finite number range");
        return result;
    }

    private static double javaRemainder(double value, double divisor) {
        return value % divisor;
    }

    private static double luaModulo(double value, double divisor) {
        return value - Math.floor(value / divisor) * divisor;
    }

    private static Object caseValue(Arguments args) {
        if (args.size() == 0) throw evalError("case expects a selector");
        Object selector = value(args, 0);
        if (selector instanceof Boolean bool) {
            int selected = bool ? 1 : 2;
            return args.size() > selected ? value(args, selected) : null;
        }
        if (selector instanceof Number number) {
            double selected = number.doubleValue();
            if (Double.isFinite(selected) && selected == Math.rint(selected)
                    && selected >= 1 && selected < args.size()) {
                return value(args, (int) selected);
            }
        }
        return args.size() > 1 ? value(args, args.size() - 1) : null;
    }

    private static Object print(Arguments args) {
        if (args.size() < 1 || args.size() > 2) {
            throw evalError("print expects one or two arguments");
        }
        Object printed = value(args, 0);
        String rendered = luaToString(printed);
        if (args.size() == 2) {
            Object label = value(args, 1);
            System.out.println(luaToString(label) + " = " + rendered);
        } else {
            System.out.println(rendered);
        }
        return printed;
    }

    private static String luaToString(Object value) {
        if (value == null) return "nil";
        if (value instanceof String string) return string;
        if (value instanceof Number number) return JBeamExpressionEvaluator.numToString(number.doubleValue());
        if (value instanceof Boolean bool) return bool ? "true" : "false";
        throw evalError("cannot print value of type " + JBeamExpressionEvaluator.typeName(value));
    }

    private static Object randomSeed(Arguments args) {
        requireCount("randomseed", args, 1);
        double seed = number(args, 0);
        if (!Double.isFinite(seed)) throw evalError("randomseed requires a finite seed");
        setRandomSeed((long) seed);
        return null;
    }

    private static synchronized double random(Arguments args) {
        if (args.size() == 0) return RANDOM.nextDouble();
        if (args.size() > 2) throw evalError("random expects zero, one, or two arguments");
        double low = args.size() == 1 ? 1.0 : number(args, 0);
        double high = number(args, args.size() - 1);
        if (!Double.isFinite(low) || !Double.isFinite(high)) {
            throw evalError("random bounds must be finite");
        }
        if (low > high) throw evalError("random lower bound exceeds upper bound");
        double width = high - low;
        if (!Double.isFinite(width)) throw evalError("random range is too wide");
        return low + width * RANDOM.nextDouble();
    }

    private static JBeamExpressionEvaluator.EvalException concatError(Arguments args) {
        if (args.size() == 0 || !(value(args, 0) instanceof java.util.Map<?, ?>)) {
            return evalError("table expected as first argument to concat");
        }
        return unsupported("concat", "table values are not represented by this evaluator");
    }

    private static JBeamExpressionEvaluator.EvalException unsupported(String name, String reason) {
        return JBeamExpressionEvaluator.err(JBeamExpressionEvaluator.EvalStatus.UNSUPPORTED,
                name + " is unsupported: " + reason);
    }

    private static JBeamExpressionEvaluator.EvalException evalError(String reason) {
        return JBeamExpressionEvaluator.err(JBeamExpressionEvaluator.EvalStatus.EVAL_ERROR, reason);
    }
}
