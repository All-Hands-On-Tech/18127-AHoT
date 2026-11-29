package org.firstinspires.ftc.teamcode.auxiliary;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Shared autonomous/teleop alliance selection for the new robot. */
public final class Navigation {
    private Navigation() {}

    public enum Alliance {
        RED("Red"),
        BLUE("Blue");

        private final String displayName;

        Alliance(String displayName) {
            this.displayName = displayName;
        }

        public String getDisplayName() {
            return displayName;
        }
    }

    public static final class AllianceSelector {
        private static Alliance selected;

        private AllianceSelector() {}

        public static void update(Gamepad gamepad1, Gamepad gamepad2) {
            if ((gamepad1 != null && gamepad1.x) || (gamepad2 != null && gamepad2.x)) selected = Alliance.BLUE;
            if ((gamepad1 != null && gamepad1.b) || (gamepad2 != null && gamepad2.b)) selected = Alliance.RED;
        }

        public static Alliance get() {
            return selected;
        }

        public static void addTelemetry(Telemetry telemetry) {
            telemetry.addData("Alliance", selected == null ? "Not selected" : selected.getDisplayName());
        }
    }
}
