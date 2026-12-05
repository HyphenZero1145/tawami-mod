package me.mzy.tawami.simulation.physics.electrics;

/** Common signal names shared by input, controllers, and physical consumers. */
public final class ElectricSignals {
    public static final String STEERING_INPUT = "steering_input";
    public static final String THROTTLE_INPUT = "throttle_input";
    public static final String BRAKE_INPUT = "brake_input";
    public static final String PARKING_BRAKE_INPUT = "parking_brake_input";
    public static final String CLUTCH_INPUT = "clutch_input";
    public static final String STARTER_INPUT = "starter_input";
    public static final String DRIVER_SHIFT_CONTROL = "driver_shift_control";
    public static final String SHIFT_MODE = "shift_mode";
    public static final String AUTO_CLUTCH = "auto_clutch";
    public static final String AUTO_REV_MATCH = "auto_rev_match";
    public static final String AUTO_UPSHIFT_LIFT = "auto_upshift_lift";
    public static final String SHIFT_UP_EVENT = "shift_up_event";
    public static final String SHIFT_DOWN_EVENT = "shift_down_event";
    public static final String RANGE_BOX_TOGGLE_EVENT = "range_box_toggle_event";
    /** BeamNG-compatible 0..1 torque-converter lock-up command. */
    public static final String LOCKUP_CLUTCH_RATIO = "lockupClutchRatio";

    private ElectricSignals() {
    }
}
