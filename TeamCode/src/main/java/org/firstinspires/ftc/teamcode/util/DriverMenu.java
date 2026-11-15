package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

public class DriverMenu {
    private static class Item {
        final String name;
        final Supplier<String> value;
        final Runnable up, down;

        Item(String name, Supplier<String> value, Runnable up, Runnable down) {
            this.name = name;
            this.value = value;
            this.up = up;
            this.down = down;
        }
    }

    private final List<Item> items = new ArrayList<>();
    private int selected = 0;

    public DriverMenu add(String name, Supplier<String> value, Runnable up, Runnable down) {
        items.add(new Item(name, value, up, down));
        return this;
    }

    public void update(Gamepad gamepad) {
        if (items.isEmpty()) return;
        if (gamepad.dpadRightWasPressed()) selected = (selected + 1) % items.size();
        if (gamepad.dpadLeftWasPressed()) selected = (selected + items.size() - 1) % items.size();
        if (gamepad.dpadUpWasPressed()) items.get(selected).up.run();
        if (gamepad.dpadDownWasPressed()) items.get(selected).down.run();
    }

    public void show(Telemetry telemetry) {
        telemetry.addLine("SETTINGS (D-pad  change) ");
        for (int i = 0; i < items.size(); i++) {
            Item it = items.get(i);
            telemetry.addLine(String.format("%s %s: %s", i == selected ? ">>" : "    ", it.name, it.value.get()));
        }
    }
}
