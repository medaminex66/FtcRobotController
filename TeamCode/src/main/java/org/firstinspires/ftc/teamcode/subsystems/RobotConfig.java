package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

public final class RobotConfig {
    private RobotConfig() {}

    public static final String FR_WHEEL = "FLwheel";
    public static final String FL_WHEEL = "FRwheel";
    public static final String BR_WHEEL = "BLwheel";
    public static final String BL_WHEEL = "BRwheel";
    public static final String PINPOINT = "pinpoint";

    public static final double PINPOINT_HEADING_SIGN = 1.0;
    public static final String INTAKE = "intake";
    public static final String INDEXER = "Index";
    public static final String SHOOTER_LEFT = "shooter_left";
    public static final String SHOOTER_RIGHT = "shooter_right";
    public static final String LIMELIGHT = "limelight";

    public static final DcMotorSimple.Direction FR_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction FL_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction BR_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction BL_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction INDEXER_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction SHOOTER_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction SHOOTER_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    public static final double DEADZONE = 0.09;
    public static final double TURN_SCALE = -0.7;

    public static final double INTAKE_POWER = 1.0;
    public static final double INTAKE_REVERSE_POWER = -1.0;
    public static final double INDEX_POWER = -1;
    public static final double NEGINDEX_POWER = 1;
    public static final double INDEX_SPEED_STEP = 5;
    public static boolean INDEXER_USE_VELOCITY = true;
    public static double INDEXER_MAX_TPS = 2960;
    public static double INDEXER_SPEED_FRACTION = 0.67;
    public static double INDEXER_P_SCALE = 0.25;

    public static final double SHOOTER_TICKS_PER_REV = 28.0;
    public static final double SHOOTER_TARGET_RPM = 2350;
    public static final double SHOOTER_RPM_TOLERANCE = 50;
    public static final double SHOOTER_MAX_RPM = 6000;
    public static final double SHOOTER_RPM_STEP = 50;

    public static final int LIMELIGHT_PIPELINE = 0;
    public static final int[] GOAL_TAG_IDS = {34, 35, 36, 37};
    public static final double ALIGN_KP = 0.01;
    public static final double ALIGN_MAX_TURN = 0.5;
    public static final double ALIGN_TOLERANCE_DEG = 2.0;

    public static double SHOOTER_NOMINAL_VOLTS = 12.0;
    public static double SHOOTER_LEFT_KS = 0.2346;
    public static double SHOOTER_LEFT_KV = 0.000208;
    public static double SHOOTER_RIGHT_KS = 0.2096;
    public static double SHOOTER_RIGHT_KV = 0.000218;
    public static double SHOOTER_KP = 0.0006;
    public static double SHOOTER_KI = 0.0003;
    public static double SHOOTER_KD = 0.0;
    public static double SHOOTER_I_ZONE_RPM = 150;
    public static double SHOOTER_I_MAX_POWER = 0.15;

    public static final String[] SPOT_NAMES = {"SPOT 1 (close)", "SPOT 2 (middle)", "SPOT 3 (far)"};
    public static double[] NECTAR_SPOT_RPMS = {3025, 2900, 3225};
    public static double[] POLLEN_SPOT_RPMS = {2100, 2400, 2800};

    public static double[] SHOT_DISTANCES_IN = {36, 60, 84, 108};
    public static double[] SHOT_RPMS =         {2100, 2350, 2700, 3100};

    public static final int RED_FIRST_TAG = 30;
    public static final int BLUE_FIRST_TAG = 38;

    public static double CAMERA_HEIGHT_IN = 14.0;
    public static double CAMERA_PITCH_DEG = 35.0;
    public static double TAG_HEIGHT_IN = 51.0;
    public static boolean VISION_USE_ROLL_CHECK = false;
    public static double DISTANCE_FILTER = 0.3;

    public static double AIM_KP = 0.015;
    public static double AIM_KD = 0.0;
    public static double AIM_KS = 0.05;
    public static double AIM_MAX_TURN = 0.5;
    public static double AIM_TOLERANCE_DEG = 1.5;
    public static double AIM_OFFSET_DEG = 0.0;
    public static double AIM_TURN_DIRECTION = -1.0;
}
