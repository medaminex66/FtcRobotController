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
    public static final DcMotorSimple.Direction INTAKE_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction INDEXER_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction SHOOTER_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction SHOOTER_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;

    public static final double DEADZONE = 0.09;
    public static final double TURN_SCALE = -0.7;

    public static final double INTAKE_POWER = 0.9;
    public static final double INTAKE_REVERSE_POWER = -0.9;
    public static final double INDEX_POWER = -0.8;
    public static final double NEGINDEX_POWER = 0.65;
    public static final double INDEX_SPEED_STEP = 5;
    public static boolean INDEXER_USE_VELOCITY = true;
    public static double INDEXER_MAX_TPS = 2960;
    public static double INDEXER_SPEED_FRACTION = 0.67;
    public static double INDEXER_P_SCALE = 0.25;
    // Jam guard: if the indexer is told to run but its encoder barely moves, it's jammed
    // (a stalled corkscrew pulls huge current and drags the battery down). It then backs up
    // for INDEXER_UNJAM_BACK_S and goes forward again by itself.
    public static boolean INDEXER_JAM_DETECT = true;
    public static double INDEXER_JAM_GRACE_S = 0.25;   // ignore the first moment while it spins up
    public static double INDEXER_JAM_TIME_S = 0.15;    // this long with no movement = jammed
    public static double INDEXER_JAM_MIN_TPS = 150;    // slower than this (ticks/s) counts as "not moving"
    // Anti-jam: on a jam, run the indexer backwards this long at this power, then go forward again
    public static double INDEXER_UNJAM_BACK_S = 0.2;
    public static double INDEXER_UNJAM_POWER = 0.5;

    public static final double SHOOTER_TICKS_PER_REV = 28.0;
    public static final double SHOOTER_TARGET_RPM = 2350;
    public static final double SHOOTER_RPM_TOLERANCE = 50;
    public static final double SHOOTER_MAX_RPM = 6000;
    public static final double SHOOTER_RPM_STEP = 50;
    public static final double SHOOTER_REVERSE_POWER = -0.9; // LT "reverse all"

    public static final int LIMELIGHT_PIPELINE = 0;
    public static final int[] GOAL_TAG_IDS = {34, 35, 36, 37};
    public static final double ALIGN_KP = 0.01;
    public static final double ALIGN_MAX_TURN = 0.5;
    public static final double ALIGN_TOLERANCE_DEG = 2.0;

    public static double SHOOTER_NOMINAL_VOLTS = 12.0;
    public static double SHOOTER_LEFT_KS = 0.1761;
    public static double SHOOTER_LEFT_KV = 0.0001940;
    public static double SHOOTER_RIGHT_KS = 0.2820;
    public static double SHOOTER_RIGHT_KV = 0.0002281;
    public static double SHOOTER_KP = 0.00700;
    public static double SHOOTER_KI = 0.00070;
    public static double SHOOTER_KD = 0.0;
    // POLLEN shots (TeleOp + the autos' starting values) use these instead. Proven in Full Auto
    // on 2026-11-27 (with POLLEN far spot = 2530 RPM, indexer 55%).
    // NECTAR keeps SHOOTER_KP / KI / KD above. KF scales the tuned kV (1.0 = as tuned).
    public static double POLLEN_SHOOTER_KP = 0.0115;
    public static double POLLEN_SHOOTER_KI = 0.0126;
    public static double POLLEN_SHOOTER_KD = 0.0002;
    public static double POLLEN_SHOOTER_KF = 1.00;
    // TeleOp indexer (corkscrew) starting speeds per piece; the INIT/driver menu can change them
    public static double NECTAR_INDEXER_PERCENT = 90;
    public static double POLLEN_INDEXER_PERCENT = 55;
    public static double SHOOTER_I_ZONE_RPM = 150;
    public static double SHOOTER_I_MAX_POWER = 0.15;

    public static final String[] SPOT_NAMES = {"SPOT 1 (close)", "SPOT 2 (middle)", "SPOT 3 (far)"};
    public static double[] NECTAR_SPOT_RPMS = {3050, 2900, 3225};
    public static double[] POLLEN_SPOT_RPMS = {2100, 2400, 2530}; // far = the autos' start spot (was 2800)

    // Distance -> RPM maps, one per piece. The robot draws straight lines between the points
    // (linear interpolation) and holds the end value past the closest / farthest point.
    // Fill these from the PHOTO screen of "Tune 6: Shot Map + PIDF". Distances must go up.
    // An empty map means "no map": TeleOp uses the spot RPMs instead.
    // NECTAR: tuned with Tune 6 (photo 2026-11-25)
    public static double[] NECTAR_MAP_DIST_IN = {45.8, 55.2, 61.1, 66.0, 74.9, 81.9};
    public static double[] NECTAR_MAP_RPM     = {2400, 3075, 3000, 3200, 3300, 3425};
    public static double[] POLLEN_MAP_DIST_IN = {};
    public static double[] POLLEN_MAP_RPM     = {};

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

    // TeleOp: run the intake automatically while the robot spins faster than this
    public static double INTAKE_SPIN_DEG_PER_S = 250;   // raise if it kicks in too easily
    public static double INTAKE_SPIN_LINGER_S = 0.3;    // keep running this long after the spin slows

    // TeleOp heading hold (Pinpoint keeps the robot straight when you aren't turning)
    public static double HEADING_HOLD_KP = 1.2;          // turn power per radian of drift
    public static double HEADING_HOLD_MAX = 0.3;         // max correction turn power
    public static double HEADING_HOLD_SETTLE_S = 0.2;    // wait after releasing turn stick before locking
    public static double HEADING_HOLD_DIRECTION = 1.0;   // flip to -1 if it turns the wrong way
}
