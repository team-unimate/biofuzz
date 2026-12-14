package org.firstinspires.ftc.teamcode.field;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import com.pedropathing.math.Pose;

import org.junit.Test;

public class HiveCellsTest {
    @Test
    public void cellFollowsFieldHalf() {
        assertEquals(HiveCells.Cell.TOP, HiveCells.forRobot(new Pose(100, Field.CENTER_Y, 0)));
        assertEquals(HiveCells.Cell.BOTTOM, HiveCells.forRobot(new Pose(100, Field.CENTER_Y - 0.1, 0)));
        assertEquals(HiveCells.Cell.TOP, HiveCells.forRobot(new Pose(20, 130, 0)));
        assertEquals(HiveCells.Cell.BOTTOM, HiveCells.forRobot(new Pose(20, 10, 0)));
    }

    @Test
    public void cellMatchesFieldGetCell() {
        Pose top = new Pose(20, 130, 0);
        Pose bottom = new Pose(20, 10, 0);
        assertSamePosition(Field.getCell(top), HiveCells.forRobot(top).pose());
        assertSamePosition(Field.getCell(bottom), HiveCells.forRobot(bottom).pose());
    }

    @Test
    public void cellPoseFollowsTunedCoordinates() {
        double originalX = Field.CELL_TOP_X;
        try {
            Field.CELL_TOP_X = originalX + 3;
            assertEquals(originalX + 3, HiveCells.Cell.TOP.pose().x(), 1e-9);
        } finally {
            Field.CELL_TOP_X = originalX;
        }
    }

    @Test
    public void bottomCellMirrorsTopCellAcrossCenterLine() {
        Pose top = Field.cellTop();
        Pose bottom = Field.cellBottom();
        assertEquals(top.x(), bottom.x(), 1e-9);
        assertEquals(Field.CENTER_Y - top.y(), bottom.y() - Field.CENTER_Y, 1e-9);
        assertEquals(58.5, bottom.y(), 1e-9);
    }

    @Test
    public void mirroredRobotsSeeTheSameCellDistance() {
        Pose topRobot = new Pose(40, 100, 0);
        Pose bottomRobot = Field.mirrorTopBottom(topRobot);
        Pose topCell = HiveCells.forRobot(topRobot).pose();
        Pose bottomCell = HiveCells.forRobot(bottomRobot).pose();
        double topDistance = Math.hypot(topCell.x() - topRobot.x(), topCell.y() - topRobot.y());
        double bottomDistance = Math.hypot(bottomCell.x() - bottomRobot.x(), bottomCell.y() - bottomRobot.y());
        assertEquals(topDistance, bottomDistance, 1e-9);
    }

    private static void assertSamePosition(Pose expected, Pose actual) {
        assertEquals(expected.x(), actual.x(), 1e-9);
        assertEquals(expected.y(), actual.y(), 1e-9);
    }

    @Test
    public void tagsMapToTheirCell() {
        assertEquals(HiveCells.Cell.TOP, HiveCells.forTag(38));
        assertEquals(HiveCells.Cell.BOTTOM, HiveCells.forTag(45));
        assertNull(HiveCells.forTag(37));
        assertNull(HiveCells.forTag(46));
    }
}
