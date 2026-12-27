package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

public final class RobotConfig {
    private RobotConfig() {}

    public static final String FR_WHEEL = "FLwheel";
    public static final String FL_WHEEL = "FRwheel";
    public static final String BR_WHEEL = "BLwheel";
    public static final String BL_WHEEL = "BRwheel";
    public static final String INTAKE = "intake";
    public static final String INDEXER = "Index";
    public static final String SHOOTER_LEFT = "shooter_left";
    public static final String SHOOTER_RIGHT = "shooter_right";
    public static final String RAMP = "ramp";
    public static final String REV_SERVO = "revServo";
    public static final String PINPOINT = "pinpoint";
    public static final String LIMELIGHT = "limelight";
    public static final String INDEXER_COLOR = "color";
    public static final String UP_COLOR = "upsense";

    public static final Direction FR_DIRECTION = Direction.REVERSE;
    public static final Direction FL_DIRECTION = Direction.FORWARD;
    public static final Direction BR_DIRECTION = Direction.REVERSE;
    public static final Direction BL_DIRECTION = Direction.FORWARD;
    public static final Direction INTAKE_DIRECTION = Direction.REVERSE;
    public static final Direction INDEXER_DIRECTION = Direction.FORWARD;
    public static final Direction SHOOTER_LEFT_DIRECTION = Direction.REVERSE;
    public static final Direction SHOOTER_RIGHT_DIRECTION = Direction.FORWARD;

    public static double NECTAR_RPM = 3280;
    public static double POLLEN_RPM = 2480;
    public static double[] NECTAR_LEFT_PIDF = {137, 0, 0, 15.5};
    public static double[] NECTAR_RIGHT_PIDF = {137, 0, 0, 13.4};
    public static double[] POLLEN_LEFT_PIDF = {150, 0, 0, 17.0};
    public static double[] POLLEN_RIGHT_PIDF = {150, 0, 0, 22.0};
    public static double NECTAR_INDEXER_PERCENT = 90;
    public static double POLLEN_INDEXER_PERCENT = 55;
    public static double NECTAR_SHOT_DROP_RPM = 366;
    public static double POLLEN_SHOT_DROP_RPM = 0;
    public static double[] NECTAR_PATH_TICKS = {370, 0, 788};

    public static final double SHOOTER_TICKS_PER_REV = 28.0;
    public static final double SHOOTER_RPM_TOLERANCE = 50;
    public static final double SHOOTER_FEED_MAX_WAIT_S = 2.5;
    public static final double FEED_ANYWAY_S = 2.0;
    public static final double SHOOTER_SHOT_DIP_RPM = 150;
    public static final double SHOOTER_RECOVER_MAX_S = 0.6;
    public static final double SHOT_DROP_EMPTY_S = 2.0;
    public static final double SHOT_DROP_MIN_GAP_RPM = 60;
    public static final int SHOT_DROP_SHOTS = 3;
    public static final double SHOOTER_MAX_RPM = 6000;
    public static final double SHOOTER_RPM_STEP = 50;
    public static final double SHOOTER_REVERSE_POWER = -0.9;
    public static final double SHOOTER_NOMINAL_VOLTS = 12.0;
    public static final double LOW_BATTERY_VOLTS = 11.5;
    public static final double TUNER_TRIM_STEP = 25;
    public static final double[] TUNER_GAIN_STEPS = {0.1, 1, 10, 50};

    public static final double INDEX_POWER = -0.8;
    public static final double NEGINDEX_POWER = 0.65;
    public static final double INDEX_SPEED_STEP = 5;
    public static final double INDEXER_MAX_TPS = 2960;
    public static final double INDEXER_SPEED_FRACTION = 0.67;
    public static final double INDEXER_P_SCALE = 0.25;
    public static final double INDEXER_JAM_GRACE_S = 0.25;
    public static final double INDEXER_JAM_TIME_S = 0.15;
    public static final double AUTO_INDEXER_JAM_GRACE_S = 0.75;
    public static final double AUTO_INDEXER_JAM_TIME_S = 0.4;
    public static final double INDEXER_JAM_MIN_TPS = 150;
    public static final double INDEXER_UNJAM_BACK_S = 0.2;
    public static final double INDEXER_UNJAM_POWER = 0.5;

    public static final double INTAKE_POWER = 0.9;
    public static final double INTAKE_REVERSE_POWER = -0.9;
    public static final double INTAKE_TELEOP_PERCENT = 98;
    public static final double INTAKE_SPIN_DEG_PER_S = 250;
    public static final double INTAKE_SPIN_LINGER_S = 0.3;

    public static final double RAMP_DOWN_POS = 0.50;
    public static final double RAMP_UP_POS = 0.78;
    public static final boolean RAMP_REVERSED = false;
    public static final double RAMP_TEST_SWEEP_PER_S = 0.05;

    public static final double REV_SERVO_POS_1 = 0.30;
    public static final double REV_SERVO_POS_2 = 0.70;
    public static final boolean REV_SERVO_REVERSED = false;
    public static final boolean REV_SERVO_OPEN_IS_SPOT_2 = false;
    public static final double REV_SERVO_RANGE_DEG = 270;
    public static final double REV_SERVO_MOVE_S = 0.3;
    public static final double REV_SERVO_NECTAR_OPEN_S = 0.5;

    public static double COLOR_RED_HUE_LOW = 330;
    public static double COLOR_RED_HUE_HIGH = 40;
    public static double COLOR_BLUE_HUE_LOW = 190;
    public static double COLOR_BLUE_HUE_HIGH = 260;
    public static double COLOR_MIN_SATURATION = 0.35;
    public static double COLOR_MIN_VALUE = 0.02;
    public static float COLOR_GAIN = 8;
    public static boolean COLOR_USE_DISTANCE = true;
    public static double COLOR_PRESENT_CM = 5.0;
    public static final int COLOR_STABLE_LOOPS = 2;
    public static final int COLOR_STABLE_LOOPS_WITH_DISTANCE = 1;
    public static final int COLOR_CLEAR_LOOPS = 3;
    public static final int COLOR_MAX_PIECES = 3;
    public static final double COLOR_SAME_PIECE_S = 0.3;
    public static final double COLOR_SHOT_WINDOW_S = 0.5;
    public static final double COLOR_NECTAR_MAX_S = 10.0;
    public static final double NECTAR_SWITCH_PIECES = 0.6;
    public static final double NECTAR_STAY_PIECES = 1.4;
    public static final double NECTAR_MARGIN_PIECES = 0.4;

    public static final double TRIGGER_THRESHOLD = 0.1;
    public static final double DEADZONE = 0.09;
    public static final double TURN_SCALE = -0.7;
    public static final double DRIVE_PERCENT_STEP = 10;
    public static final double PINPOINT_HEADING_SIGN = 1.0;
    public static final double HEADING_HOLD_KP = 1.2;
    public static final double HEADING_HOLD_MAX = 0.3;
    public static final double HEADING_HOLD_SETTLE_S = 0.2;
    public static final double HEADING_HOLD_DIRECTION = 1.0;

    public static final int LIMELIGHT_PIPELINE = 0;
    public static final int RED_FIRST_TAG = 30;
    public static final int BLUE_FIRST_TAG = 38;
    public static final double CAMERA_HEIGHT_IN = 14.0;
    public static double CAMERA_PITCH_DEG = 35.0;
    public static final double TAG_HEIGHT_IN = 51.0;
    public static boolean VISION_USE_ROLL_CHECK = false;
    public static final double DISTANCE_FILTER = 0.3;

    public static double AIM_KP = 0.015;
    public static double AIM_KD = 0.0;
    public static double AIM_KS = 0.05;
    public static double AIM_MAX_TURN = 0.5;
    public static double AIM_TOLERANCE_DEG = 1.5;
    public static double AIM_OFFSET_DEG = 0.0;
    public static double AIM_SIDE_OFFSET_DEG = -7.0;
    public static final int[] AIM_SIDE_TAGS = {33, 34, 41, 42};
    public static double AIM_TURN_DIRECTION = -1.0;
    public static final double AIM_OFFSET_STEP_DEG = 0.5;
    public static final double AIM_GIVE_UP_DEG = 15;

    public static final double FIELD_IN = 144.0;
    public static final double WALL_GAP = 9.0;
    public static final double AUTO_RPM_STEP = 10;
    public static final double AUTO_SPIN_UP_MAX_S = 3.0;
    public static final double AUTO_SHOT_GAP_S = 0.3;
    public static final int AUTO_SHOTS = 4;
    public static final double AUTO_AFTER_LAST_SHOT_S = 0.25;
    public static final double AUTO_AFTER_ALIGN_S = 0.3;
    public static final double AUTO_INTAKE_WAIT_S = 1.0;
    public static final double AUTO_LEG_TIMEOUT_S = 3.0;
    public static final double AUTO_LONG_LEG_TIMEOUT_S = 5.0;
    public static final double AUTO_PARK_TIMEOUT_S = 5.0;
    public static final double AUTO_PARK_AT_S = 26.0;
    public static final double AUTO_GARDEN_PERCENT = 50;
    public static final double AUTO_ALIGN_SETTLE_S = 0.15;
    public static final double AUTO_ALIGN_TURN_TIMEOUT_S = 1.0;
    public static final double AUTO_STALL_WINDOW_S = 0.2;
    public static final double AUTO_STALL_MIN_IN = 0.4;
    public static final double AUTO_STALL_GRACE_S = 0.4;
    public static final double AUTO_WALL_CLOSE_IN = 3.5;

    public static final double TWO_TIP_TOP_SPOT_RPM_BOOST = 50;
    public static final double TWO_TIP_FEED_S = 4.0;
    public static final double TWO_TIP_PARK_AT_S = 27.0;
    public static final double HIVE_X = 71.5;
    public static final double HIVE_Y = 71.0;
    public static final double HIVE_TURN_TIMEOUT_S = 1.5;
    public static final double HIVE_LOOK_S = 0.5;
    public static final double RAMP_PUSH_S = 0.5;
    public static final double RAMP_NUDGE = 0.002;
    public static final int TWO_TIP_ALIGN_TRIES = 1;
    public static final double TWO_TIP_TAG_WAIT_S = 0.3;
    public static final double FLOWER_FEED_S = 4.0;
    public static final double FLOWER_LINE_UP_S = 0.25;
    public static final int FLOWER_ALIGN_TRIES = 3;
    public static final double FLOWER_TAG_WAIT_S = 0.5;
    public static final double FULL_AUTO_FEED_S = 5.0;
    public static final int FULL_AUTO_SWEEPS = 3;
    public static final double PRELOAD_FEED_S = 5.0;
    public static final double PRELOAD_TAG_TIMEOUT_S = 10.0;
    public static final double PARK_FORWARD_SPEED = 0.90;
}
