package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

public class LiveTuner {
    private static class Param {
        final String name;
        final DoubleSupplier get;
        final DoubleConsumer set;
        final double step;

        Param(String name, DoubleSupplier get, DoubleConsumer set, double step) {
            this.name = name;
            this.get = get;
            this.set = set;
            this.step = step;
        }
    }

    private final List<Param> params = new ArrayList<>();
    private int selected = 0;

    public LiveTuner add(String name, DoubleSupplier get, DoubleConsumer set, double step) {
        params.add(new Param(name, get, set, step));
        return this;
    }

    public void update(Gamepad gamepad) {
        if (params.isEmpty()) return;
        if (gamepad.dpadRightWasPressed()) selected = (selected + 1) % params.size();
        if (gamepad.dpadLeftWasPressed()) selected = (selected + params.size() - 1) % params.size();

        Param p = params.get(selected);
        double step = gamepad.left_trigger > 0.5 ? p.step / 10 : p.step;
        if (gamepad.dpadUpWasPressed()) p.set.accept(p.get.getAsDouble() + step);
        if (gamepad.dpadDownWasPressed()) p.set.accept(Math.max(0, p.get.getAsDouble() - step));
    }

    public void show(Telemetry telemetry) {
        telemetry.addLine("values (D-pad  change, hold LT = fine) ");
        for (int i = 0; i < params.size(); i++) {
            Param p = params.get(i);
            telemetry.addLine(String.format("%s %s = %s", i == selected ? ">>" : "  ",
                    p.name, format(p.get.getAsDouble())));
        }
    }

    private static String format(double v) {
        if (v == 0) return "0";
        if (Math.abs(v) < 0.01) return String.format("%.7f", v);
        return String.format("%.4f", v);
    }
}
