package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.SwitchableLight;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class IndexerColorSubsystem {
    public enum Seen { NOTHING, RED, BLUE }

    public static float RED_HUE_LOW = 330, RED_HUE_HIGH = 40;
    public static float BLUE_HUE_LOW = 190, BLUE_HUE_HIGH = 260;
    public static float MIN_SATURATION = 0.35f;
    public static float MIN_VALUE = 0.02f;
    public static int STABLE_LOOPS = 2;
    public static int STABLE_LOOPS_WITH_DISTANCE = 1;
    public static int CLEAR_LOOPS = 3;
    public static boolean USE_DISTANCE = true;
    public static double PRESENT_CM = 5.0;
    public static float DEFAULT_GAIN = 8;

    private final NormalizedColorSensor sensor;
    private final DistanceSensor distance;
    private float gain = DEFAULT_GAIN;
    private final float[] hsv = new float[3];
    private NormalizedRGBA rgba = new NormalizedRGBA();
    private double distCm = Double.NaN;
    private boolean present = false;

    private Seen seen = Seen.NOTHING;
    private Seen candidate = Seen.NOTHING;
    private int sameCount = 0;
    private boolean newPiece = false;

    private final String name;

    public IndexerColorSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, RobotConfig.INDEXER_COLOR);
    }

    public IndexerColorSubsystem(HardwareMap hardwareMap, String configName) {
        name = configName;
        sensor = hardwareMap.get(NormalizedColorSensor.class, configName);
        if (sensor instanceof SwitchableLight) ((SwitchableLight) sensor).enableLight(true);
        distance = sensor instanceof DistanceSensor ? (DistanceSensor) sensor : null;
        sensor.setGain(gain);
    }

    public static IndexerColorSubsystem tryCreate(HardwareMap hardwareMap, String configName) {
        if (hardwareMap.tryGet(NormalizedColorSensor.class, configName) == null) return null;
        return new IndexerColorSubsystem(hardwareMap, configName);
    }

    public String getName() {
        return name;
    }

    public void update() {
        rgba = sensor.getNormalizedColors();
        toHsv(rgba.red, rgba.green, rgba.blue, hsv);

        distCm = distance != null ? distance.getDistance(DistanceUnit.CM) : Double.NaN;
        boolean useDistance = usesDistance();
        present = !useDistance || distCm <= PRESENT_CM;

        Seen now = Seen.NOTHING;
        if (present && hsv[1] >= MIN_SATURATION && hsv[2] >= MIN_VALUE) {
            if (hsv[0] >= RED_HUE_LOW || hsv[0] <= RED_HUE_HIGH) now = Seen.RED;
            else if (hsv[0] >= BLUE_HUE_LOW && hsv[0] <= BLUE_HUE_HIGH) now = Seen.BLUE;
        }

        if (now == candidate) sameCount++;
        else { candidate = now; sameCount = 1; }
        int needed = candidate == Seen.NOTHING ? CLEAR_LOOPS
                : useDistance ? STABLE_LOOPS_WITH_DISTANCE : STABLE_LOOPS;
        if (sameCount >= needed && candidate != seen) {
            seen = candidate;
            if (seen != Seen.NOTHING) newPiece = true;
        }
    }

    public Seen getSeen() {
        return seen;
    }

    public boolean seesColor() {
        return seen != Seen.NOTHING;
    }

    public boolean consumeNewPiece() {
        boolean n = newPiece;
        newPiece = false;
        return n;
    }

    public void setGain(float gain) {
        this.gain = Math.max(1, gain);
        sensor.setGain(this.gain);
    }

    public float getGain() {
        return gain;
    }

    public float getHue() { return hsv[0]; }
    public float getSaturation() { return hsv[1]; }
    public float getValue() { return hsv[2]; }
    public NormalizedRGBA getRgba() { return rgba; }

    public double getDistanceCm() {
        return distCm;
    }

    public boolean usesDistance() {
        return USE_DISTANCE && distance != null && !Double.isNaN(distCm);
    }

    public boolean isPresent() {
        return present;
    }

    private static void toHsv(float r, float g, float b, float[] out) {
        float max = Math.max(r, Math.max(g, b)), min = Math.min(r, Math.min(g, b));
        float d = max - min;
        float h;
        if (d <= 0) h = 0;
        else if (max == r) h = 60 * (((g - b) / d) % 6);
        else if (max == g) h = 60 * ((b - r) / d + 2);
        else h = 60 * ((r - g) / d + 4);
        if (h < 0) h += 360;
        out[0] = h;
        out[1] = max <= 0 ? 0 : d / max;
        out[2] = max;
    }
}
