package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

public abstract class TwoSpotServo {
    private static final Map<String, Boolean> AT_SPOT_2 = new HashMap<>();

    private final String configName, name1, name2;
    private final File savedSpots;
    private final double codePos1, codePos2;
    private final Servo servo;
    private double pos1, pos2;
    private boolean fromFile = false;

    protected TwoSpotServo(HardwareMap hardwareMap, String configName, String fileName, boolean reversed,
                           String name1, double codePos1, String name2, double codePos2) {
        this.configName = configName;
        this.name1 = name1;
        this.name2 = name2;
        this.codePos1 = codePos1;
        this.codePos2 = codePos2;
        savedSpots = AppUtil.getInstance().getSettingsFile(fileName);
        loadSpots();
        servo = hardwareMap.tryGet(Servo.class, configName);
        if (servo == null) return;
        if (servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    private void loadSpots() {
        pos1 = codePos1;
        pos2 = codePos2;
        fromFile = false;
        if (!savedSpots.exists()) return;
        try {
            String[] parts = ReadWriteFile.readFile(savedSpots).trim().split(",");
            double saved1 = Double.parseDouble(parts[0]), saved2 = Double.parseDouble(parts[1]);
            pos1 = saved1;
            pos2 = saved2;
            fromFile = true;
        } catch (Exception e) {
            fromFile = false;
        }
    }

    public void saveSpots(double spot1, double spot2) {
        ReadWriteFile.writeFile(savedSpots, String.format(Locale.US, "%.4f,%.4f", spot1, spot2));
        loadSpots();
    }

    public void clearSaved() {
        if (savedSpots.exists()) savedSpots.delete();
        loadSpots();
    }

    protected void startAtSpot2(boolean spot2) {
        if (!AT_SPOT_2.containsKey(configName)) AT_SPOT_2.put(configName, spot2);
    }

    public void toSpot1() {
        AT_SPOT_2.put(configName, false);
        apply();
    }

    public void toSpot2() {
        AT_SPOT_2.put(configName, true);
        apply();
    }

    public void toggle() {
        if (isAtSpot2()) toSpot1(); else toSpot2();
    }

    public void hold() {
        if (servo instanceof ServoImplEx) ((ServoImplEx) servo).setPwmEnable();
        apply();
    }

    private void apply() {
        setPosition(isAtSpot2() ? pos2 : pos1);
    }

    public void setPosition(double position) {
        if (servo != null) servo.setPosition(position);
    }

    public boolean isAtSpot2() {
        return Boolean.TRUE.equals(AT_SPOT_2.get(configName));
    }

    public double getPos1() {
        return pos1;
    }

    public double getPos2() {
        return pos2;
    }

    public boolean isConnected() {
        return servo != null;
    }

    public String spotsSource() {
        return String.format(Locale.US, "%s %.3f  %s %.3f  (%s)", name1, pos1, name2, pos2,
                fromFile ? "saved on the robot" : "RobotConfig");
    }
}
