package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.Locale;

public class RampSubsystem {
    private final Servo servo;
    private static boolean lastUp = false;
    private boolean moved = false;
    private double upPos = RobotConfig.RAMP_UP_POS;
    private double downPos = RobotConfig.RAMP_DOWN_POS;
    private boolean fromFile = false;

    private static File spotsFile() {
        return AppUtil.getInstance().getSettingsFile("ramp.txt");
    }

    public static void saveSpots(double down, double up) {
        ReadWriteFile.writeFile(spotsFile(), String.format(Locale.US, "%.3f,%.3f", down, up));
    }

    public static void clearSaved() {
        File f = spotsFile();
        if (f.exists()) f.delete();
    }

    public RampSubsystem(HardwareMap hardwareMap) {
        try {
            File f = spotsFile();
            if (f.exists()) {
                String[] parts = ReadWriteFile.readFile(f).trim().split(",");
                downPos = Double.parseDouble(parts[0]);
                upPos = Double.parseDouble(parts[1]);
                fromFile = true;
            }
        } catch (Exception e) {
            fromFile = false;
            upPos = RobotConfig.RAMP_UP_POS;
            downPos = RobotConfig.RAMP_DOWN_POS;
        }
        servo = hardwareMap.tryGet(Servo.class, RobotConfig.RAMP);
        if (servo == null) return;
        if (RobotConfig.RAMP_FULL_RANGE && servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        servo.setDirection(RobotConfig.RAMP_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    public void up() {
        lastUp = true;
        apply();
    }

    public void down() {
        lastUp = false;
        apply();
    }

    public void toggle() {
        if (lastUp) down(); else up();
    }

    public void setPosition(double position) {
        if (servo == null) return;
        servo.setPosition(position);
        moved = true;
    }

    private void apply() {
        setPosition(lastUp ? upPos : downPos);
    }

    public boolean isUp() {
        return lastUp;
    }

    public double getUpPos() {
        return upPos;
    }

    public double getDownPos() {
        return downPos;
    }

    public String spotsSource() {
        return String.format(Locale.US, "DOWN %.2f  UP %.2f  (%s)", downPos, upPos,
                fromFile ? "saved by Ramp Test" : "RobotConfig");
    }

    public boolean isConnected() {
        return servo != null;
    }

    public String status() {
        if (servo == null) return "NO \"" + RobotConfig.RAMP + "\" SERVO IN CONFIG";
        if (!moved) return "holding still, TRIANGLE goes " + (lastUp ? "DOWN" : "UP");
        return lastUp ? "UP" : "DOWN";
    }
}
