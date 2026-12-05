package org.firstinspires.ftc.teamcode.field;

import com.pedropathing.math.Pose;

import java.util.function.Supplier;

public final class HiveCells {
    public static final double[] TAG_OFFSETS_IN = {-6.5, -2.75, 2.75, 6.5};

    public enum Cell {
        TOP(38, Field::cellTop),
        BOTTOM(42, Field::cellBottom);

        public final int firstTagId;
        private final Supplier<Pose> pose;

        Cell(int firstTagId, Supplier<Pose> pose) {
            this.firstTagId = firstTagId;
            this.pose = pose;
        }

        public Pose pose() {
            return pose.get();
        }

        public int tagIndex(int tagId) {
            int index = tagId - firstTagId;
            return index >= 0 && index < TAG_OFFSETS_IN.length ? index : -1;
        }
    }

    public static Cell forTag(int tagId) {
        for (Cell cell : Cell.values()) {
            if (cell.tagIndex(tagId) >= 0) return cell;
        }
        return null;
    }

    public static Cell forRobot(Pose robotPose) {
        return Field.isTopHalf(robotPose) ? Cell.TOP : Cell.BOTTOM;
    }

    private HiveCells() {
    }
}
