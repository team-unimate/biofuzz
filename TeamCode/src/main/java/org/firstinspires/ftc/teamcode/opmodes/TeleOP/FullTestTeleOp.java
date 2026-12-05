package org.firstinspires.ftc.teamcode.opmodes.TeleOP;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.util.TelemetryData;

import org.firstinspires.ftc.teamcode.commands.IntakeFlower.IntakeFlowerDown;
import org.firstinspires.ftc.teamcode.commands.IntakeFlower.IntakeFlowerUp;
import org.firstinspires.ftc.teamcode.commands.TransferSequence;
import org.firstinspires.ftc.teamcode.commands.field.ResetPose;
import org.firstinspires.ftc.teamcode.commands.field.ResetHeading;
import org.firstinspires.ftc.teamcode.commands.intake.intakeOff;
import org.firstinspires.ftc.teamcode.commands.intake.intakeOn;
import org.firstinspires.ftc.teamcode.commands.intake.intakeReverse;
import com.pedropathing.api.PoseFactory;

import org.firstinspires.ftc.teamcode.commands.intake.intakeToShooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.indicator.Indicator;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intakeFlower.IntakeFlower;
import org.firstinspires.ftc.teamcode.subsystems.pollensensor.PollenSensor;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretHistory;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretMath;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretMotor;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretMotorConstants;
import org.firstinspires.ftc.teamcode.util.PosePersistency;
import org.firstinspires.ftc.teamcode.vision.CellLocator;
import org.firstinspires.ftc.teamcode.vision.CellObservation;
import org.firstinspires.ftc.teamcode.vision.Limelight;

import java.util.Locale;

@Config
@TeleOp(name = "Full Test TeleOp")
public class FullTestTeleOp extends CommandOpMode {
    public static double START_X_IN = 133;
    public static double START_Y_IN = 132;
    public static double START_HEADING_DEG = -90;

    private Follower follower;
    private Intake intake;
    private IntakeFlower flower;
    private Gate gate;
    private PollenSensor pollenSensor;
    private Indicator indicator;
    private Shooter shooter;
    private TurretMotor turret;
    private Limelight limelight;
    private GamepadEx driver;
    private TelemetryData telemetryData;

    private boolean useSavedPose;
    private boolean shooterOn = true;

    @Override
    public void initialize() {
        super.reset();

        follower = Constants.createFollower(hardwareMap);
        TurretHistory history = new TurretHistory();
        limelight = new Limelight(hardwareMap, history,
                () -> TurretMotorConstants.MOTOR_TURRET_FWD, () -> TurretMotorConstants.MOTOR_TURRET_LEFT);
        turret = new TurretMotor(hardwareMap, limelight, history, follower::pose);
        shooter = new Shooter(hardwareMap, turret::getDistance);
        intake = new Intake(hardwareMap);
        flower = new IntakeFlower(hardwareMap, intake);
        gate = new Gate(hardwareMap);
        pollenSensor = new PollenSensor(hardwareMap);
        indicator = new Indicator(hardwareMap, turret::isAimed, pollenSensor::isPresent);
        register(limelight, turret, shooter, intake, flower, gate, pollenSensor, indicator);

        driver = new GamepadEx(gamepad1);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetryData = new TelemetryData(telemetry);

        useSavedPose = PosePersistency.hasPose();

        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenActive(new intakeToShooter(intake));
        driver.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER).whenInactive(new intakeOff(intake));
        driver.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(new TransferSequence(intake, gate));
        driver.getGamepadButton(GamepadKeys.Button.Y).whenActive(new intakeReverse(intake));
        driver.getGamepadButton(GamepadKeys.Button.Y).whenInactive(new intakeOff(intake));

        driver.getGamepadButton(GamepadKeys.Button.A).whenPressed(new ResetPose(follower));
        driver.getGamepadButton(GamepadKeys.Button.B).whenPressed(
                () -> TurretMotorConstants.USE_VISION = !TurretMotorConstants.USE_VISION);

        driver.getGamepadButton(GamepadKeys.Button.DPAD_UP).whenPressed(new IntakeFlowerUp(flower));
        driver.getGamepadButton(GamepadKeys.Button.DPAD_DOWN).whenPressed(new IntakeFlowerDown(flower));
        driver.getGamepadButton(GamepadKeys.Button.START).whenPressed(
                new ResetHeading(follower, () -> 0));
    }

    @Override
    public void initialize_loop() {
        if (gamepad1.y) {
            PosePersistency.clear();
            useSavedPose = false;
            turret.zeroHere();
        }

        turret.readEncoder();
        telemetryData.addData("Controls", "Y = ignore saved pose and zero turret here");
        telemetryData.addData("Start pose", useSavedPose ? "saved " + PosePersistency.getPose(null) : "dashboard START_*");
        telemetryData.addData("Turret deg", Math.toDegrees(turret.getAngle()));
        telemetryData.addData("Turret ticks", turret.getTicks());
        telemetryData.addData("Encoder fault", turret.isEncoderFault());
        telemetryData.update();
    }

    @Override
    public void preRun() {
        turret.clearPreShootPose();
        Pose start = PoseFactory.degrees().of(START_X_IN, START_Y_IN, START_HEADING_DEG);
        follower.setPose(useSavedPose ? PosePersistency.getPose(start) : start);
        turret.setState(TurretMotor.State.AIM);
    }

    @Override
    public void run() {
        follower.manual(ManualDrive.fieldCentric(
                gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        ));
        follower.update();

        shooter.setTargetRPM(ShooterConstants.TUNING_RPM);
        shooter.setState(shooterOn ? Shooter.State.FIXED : Shooter.State.OFF);

        super.run();

        PosePersistency.savePose(follower.pose());

        telemetryData.addData("Pose", follower.pose());
        telemetryData.addData("Intake state", intake.getState());
        telemetryData.addData("Flower state", flower.getState());
        pollenSensor.addTelemetry(telemetryData);
        indicator.addTelemetry(telemetryData);
        gate.addTelemetry(telemetryData);
        telemetryData.addData("TUNING_RPM", ShooterConstants.TUNING_RPM);
        shooter.addTelemetry(telemetryData);
        turret.addTelemetry(telemetryData);
        addLimelightTelemetry();
        telemetryData.update();
    }

    private void addLimelightTelemetry() {
        Pose pose = follower.pose();
        telemetryData.addData("LL correction", TurretMotorConstants.USE_VISION ? "ON" : "OFF");
        telemetryData.addData("LL connected", limelight.isConnected());
        telemetryData.addData("LL valid result", limelight.hasValidResult());
        telemetryData.addData("LL frame age ms", limelight.getFrameAgeMs());
        StringBuilder ids = new StringBuilder();
        for (CellLocator.TagPoint tag : limelight.getTagPoints()) ids.append(tag.id).append(' ');
        telemetryData.addData("LL tags", ids.length() == 0 ? "none" : ids.toString().trim());
        telemetryData.addData("LL lock (tags seen)", turret.isSeen());
        telemetryData.addData("LL bias deg", Math.toDegrees(turret.getBias()));

        if (turret.getCell() == null) {
            telemetryData.addData("LL cell", "none");
            return;
        }
        CellObservation obs = limelight.getObservation(turret.getCell());
        if (obs == null) {
            telemetryData.addData("LL cell", turret.getCell() + " not seen");
            return;
        }

        double[] pivot = TurretMath.pivot(pose.x(), pose.y(), pose.heading(),
                TurretMotorConstants.MOTOR_TURRET_FWD, TurretMotorConstants.MOTOR_TURRET_LEFT);
        double cellX = turret.getCell().pose().x();
        double cellY = turret.getCell().pose().y();
        double odomAngle = TurretMath.odomAngle(pivot[0], pivot[1], pose.heading(), cellX, cellY);
        double odomDistance = Math.hypot(cellX - pivot[0], cellY - pivot[1]);
        double visionAngle = TurretMath.visionAngle(obs.turretAngleAtCapture, obs.bearing, pose.heading(), obs.headingAtCapture);
        double disagree = Math.toDegrees(TurretMath.wrap(visionAngle - odomAngle));

        telemetryData.addData("LL cell", turret.getCell() + " (" + obs.tagCount() + " tags)");
        telemetryData.addData("LL vision / odom angle deg",
                String.format(Locale.US, "%.1f / %.1f", Math.toDegrees(visionAngle), Math.toDegrees(odomAngle)));
        telemetryData.addData("LL vision - odom angle deg", disagree);
        telemetryData.addData("LL accepted", Math.abs(disagree) <= TurretMotorConstants.VISION_MAX_DISAGREE_DEG);
        telemetryData.addData("LL vision / odom distance in",
                String.format(Locale.US, "%.1f / %.1f", obs.distance, odomDistance));
    }

    @Override
    public void end() {
        PosePersistency.savePose(follower.pose());
        intake.setState(Intake.State.OFF);
        shooter.setState(Shooter.State.OFF);
        TurretMotorConstants.USE_VISION = true;
    }
}
