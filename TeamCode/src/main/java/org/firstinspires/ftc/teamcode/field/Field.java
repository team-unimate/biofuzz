package org.firstinspires.ftc.teamcode.field;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;

@Config
public class Field {
    public static final double WIDTH = 141.5;
    public static final double CENTER_X = WIDTH / 2;
    public static final double CENTER_Y = WIDTH / 2;

    public static double CELL_TOP_X = 81;
    public static double CELL_TOP_Y = 83;

    public static double mirrorX(double x) {
        return WIDTH - x;
    }

    public static double mirrorY(double y) {
        return WIDTH - y;
    }

    public static Pose mirrorTopBottom(Pose pose) {
        return new Pose(pose.x(), mirrorY(pose.y()), -pose.heading());
    }

    public static boolean isTopHalf(Pose pose) {
        return pose.y() >= CENTER_Y;
    }

    public static Pose cellTop() {
        return new Pose(CELL_TOP_X, CELL_TOP_Y, 0);
    }

    public static Pose cellBottom() {
        return mirrorTopBottom(cellTop());
    }

    public static Pose getCell(Pose robotPose) {
        return isTopHalf(robotPose) ? cellTop() : cellBottom();
    }
}
