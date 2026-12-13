package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.Locale;

public class RevServoSubsystem {
    private final Servo servo;
    private static boolean lastAtSpot2 = false;
    private boolean moved = false;
    private double pos1 = RobotConfig.REV_SERVO_POS_1;
    private double pos2 = RobotConfig.REV_SERVO_POS_2;
    private boolean fromFile = false;

    private static File spotsFile() {
        return AppUtil.getInstance().getSettingsFile("revservo.txt");
    }

    public static void saveSpots(double spot1, double spot2) {
        ReadWriteFile.writeFile(spotsFile(), String.format(Locale.US, "%.3f,%.3f", spot1, spot2));
    }

    public static void clearSaved() {
        File f = spotsFile();
        if (f.exists()) f.delete();
    }

    public RevServoSubsystem(HardwareMap hardwareMap) {
        try {
            File f = spotsFile();
            if (f.exists()) {
                String[] parts = ReadWriteFile.readFile(f).trim().split(",");
                pos1 = Double.parseDouble(parts[0]);
                pos2 = Double.parseDouble(parts[1]);
                fromFile = true;
            }
        } catch (Exception e) {
            fromFile = false;
            pos1 = RobotConfig.REV_SERVO_POS_1;
            pos2 = RobotConfig.REV_SERVO_POS_2;
        }
        servo = hardwareMap.tryGet(Servo.class, RobotConfig.REV_SERVO);
        if (servo == null) return;
        if (servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        servo.setDirection(RobotConfig.REV_SERVO_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    public void toSpot1() {
        lastAtSpot2 = false;
        apply();
    }

    public void toSpot2() {
        lastAtSpot2 = true;
        apply();
    }

    public void toggle() {
        if (lastAtSpot2) toSpot1(); else toSpot2();
    }

    public void open() {
        if (RobotConfig.REV_SERVO_OPEN_IS_SPOT_2) toSpot2(); else toSpot1();
    }

    public void close() {
        if (RobotConfig.REV_SERVO_OPEN_IS_SPOT_2) toSpot1(); else toSpot2();
    }

    public void setPosition(double position) {
        if (servo == null) return;
        servo.setPosition(position);
        moved = true;
    }

    private void apply() {
        setPosition(lastAtSpot2 ? pos2 : pos1);
    }

    public boolean isAtSpot2() {
        return lastAtSpot2;
    }

    public double getPos1() {
        return pos1;
    }

    public double getPos2() {
        return pos2;
    }

    public String spotsSource() {
        return String.format(Locale.US, "SPOT 1 %.2f  SPOT 2 %.2f  (%s)", pos1, pos2,
                fromFile ? "saved by REV Servo Test" : "RobotConfig");
    }

    public boolean isConnected() {
        return servo != null;
    }

    public String status() {
        if (servo == null) return "NO \"" + RobotConfig.REV_SERVO + "\" SERVO IN CONFIG";
        if (!moved) return "holding still, SHARE goes to SPOT " + (lastAtSpot2 ? "1" : "2");
        return lastAtSpot2 ? "SPOT 2" : "SPOT 1";
    }
}
