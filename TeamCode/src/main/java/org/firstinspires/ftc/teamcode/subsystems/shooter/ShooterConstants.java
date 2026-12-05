package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
public class ShooterConstants {
    public static String MOTOR_NAME = "shooter";
    public static boolean MOTOR_REVERSED = false;
    public static double TICKS_PER_REV = 28;
    public static double MAX_RPM = 6000;

    public static PIDFCoefficients FLYWHEEL_PIDF_COEFFICIENTS = new PIDFCoefficients(0.03, 0, 0, 0.00052);
    public static double SHOOTER_TOLERANCE_RPM = 10;

    public static double[] SHOOTER_DIST_IN = {54.1, 56.4, 62.1, 65.4};
    public static double[] SHOOTER_RPM = {1575, 1645, 1655, 1675};
    public static double TUNING_RPM = 1800;
}
