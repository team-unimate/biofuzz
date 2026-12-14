package org.firstinspires.ftc.teamcode.opmodes.Autonomous;


import static org.firstinspires.ftc.teamcode.opmodes.Autonomous.testMatch.AIM_TIMEOUT_MS;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.commands.IntakeFlower.IntakeFlowerDown;
import org.firstinspires.ftc.teamcode.commands.IntakeFlower.IntakeFlowerUp;
import org.firstinspires.ftc.teamcode.commands.TransferSequence;
import org.firstinspires.ftc.teamcode.commands.shooting.ClearPreShootPose;
import org.firstinspires.ftc.teamcode.commands.shooting.PreShootPose;
import org.firstinspires.ftc.teamcode.commands.intake.intakeOff;
import org.firstinspires.ftc.teamcode.commands.intake.intakeOn;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.indicator.Indicator;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intakeFlower.IntakeFlower;
import org.firstinspires.ftc.teamcode.subsystems.pollensensor.PollenSensor;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.shooter.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretMotor;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretHistory;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretMotorConstants;
import org.firstinspires.ftc.teamcode.util.PosePersistency;
import org.firstinspires.ftc.teamcode.vision.Limelight;


@Autonomous(name = "stealAnd3Flowers", group = "Autonomous")
public class stealAnd3Hives extends CommandOpMode {


    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private TurretMotor turret;
    private IntakeFlower flower;
    private Gate gate;
    private PollenSensor pollenSensor;
    private Limelight limelight;
    private Indicator indicator;


    private Pose start;
    private Pose initScoreSteal;
    private Pose initScoreStealControl1;
    private Pose stealAdjustAngleStart;
    private Pose stealAdjustAngle;
    private Pose shootFlowerDownShoot;
    private Pose toFlowerSideStart;
    private Pose toFlowerSide;
    private Pose toShootInGardenStart;
    private Pose toShootInGarden;
    private Pose toShootInGardenControl1;
    private Pose takeGarden;
    private Pose toParkStart;
    private Pose toPark;
    private Pose toParkControl1;


    private void buildPoses() {
        PoseFactory poseFactory = PoseFactory.degrees();


        start = poseFactory.of(86, 133, 180);
        initScoreSteal = poseFactory.of(51.9891, 129.6223, 120);
        initScoreStealControl1 = poseFactory.of(68.8671, 121.9965, 0);
        stealAdjustAngleStart = poseFactory.of(51.9891, 129.6223, 120);
        stealAdjustAngle = poseFactory.of(58.8171, 124.1608, -80);
        shootFlowerDownShoot = poseFactory.of(92.9112, 11.9695, -80);
        toFlowerSideStart = poseFactory.of(92.9112, 11.9695, -80);
        toFlowerSide = poseFactory.of(129.5306, 95.1629, 0);
        toShootInGardenStart = poseFactory.of(129.5306, 95.1629, 0);
        toShootInGarden = poseFactory.of(133.2043, 126.9234, 90);
        toShootInGardenControl1 = poseFactory.of(123.4235, 107.5156, 0);
        takeGarden = poseFactory.of(133.5599, 133.2044, 90);
        toParkStart = poseFactory.of(133.5599, 133.2044, 90);
        toPark = poseFactory.of(126.4493, 49.7739, -90);
        toParkControl1 = poseFactory.of(123.5602, 104.0386, 0);
    }


    public Command autoRoutine() {
        return new SequentialCommandGroup(
                new WaitUntilCommand(() -> turret.isAimed() && shooter.flywheelReady()).withTimeout(AIM_TIMEOUT_MS),
                new TransferSequence(intake, gate),
                new PreShootPose(turret, shooter, shootFlowerDownShoot),
                new intakeOn(intake),
                new IntakeFlowerDown(flower),
                new FollowPathCommand(follower, initScoreSteal()),
                new WaitCommand(500),
                new intakeOff(intake),
                new FollowPathCommand(follower, stealAdjustAngle()),
                new IntakeFlowerUp(flower),
                new FollowPathCommand(follower, shootFlowerDownShoot()),
                new ClearPreShootPose(turret),
                new TransferSequence(intake, gate),
                new intakeOn(intake),
                new WaitCommand(500),
                new TransferSequence(intake, gate),
                new PreShootPose(turret, shooter, toShootInGarden),
                new FollowPathCommand(follower, toFlowerSide()),
                new WaitCommand(500),
                new FollowPathCommand(follower, toShootInGarden()),
                new IntakeFlowerUp(flower),
                new ClearPreShootPose(turret),
                new TransferSequence(intake, gate),
                new PreShootPose(turret, shooter, takeGarden),
                new FollowPathCommand(follower, takeGarden()),
                new WaitCommand(500),
                new ClearPreShootPose(turret),
                new TransferSequence(intake, gate),
                new FollowPathCommand(follower, toPark())
        );
    }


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
        flower.setState(IntakeFlower.State.UP);
    }

    @Override
    public void initialize_loop() {
        if (gamepad1.y) turret.zeroHere();
        telemetry.addData("Controls", "Y = ZERO HERE TURRET (point it forward)");
        telemetry.addData("Turret angle deg (point it forward)", Math.toDegrees(turret.getAngle()));
        telemetry.update();
    }

    @Override
    public void preRun() {
        turret.clearPreShootPose();
        buildPoses();
        follower.setPose(start);
        follower.update();
        PosePersistency.savePose(start);
        turret.setState(TurretMotor.State.AIM);
        shooter.setState(Shooter.State.DISTANCE);
        schedule(autoRoutine());
    }

    @Override
    public void run() {
        super.run();
        follower.update();
        PosePersistency.savePose(follower.pose());

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        telemetry.addData("Turret aimed", turret.isAimed());
        telemetry.addData("Shooter Ready", shooter.flywheelReady());

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }

        telemetry.update();
    }

    public Path initScoreSteal() {
        return Paths.curve(start, initScoreStealControl1, initScoreSteal).linear(start, initScoreSteal);
    }


    public Path stealAdjustAngle() {
        return Paths.line(stealAdjustAngleStart, stealAdjustAngle).linear(stealAdjustAngleStart, stealAdjustAngle);
    }


    public Path shootFlowerDownShoot() {
        return Paths.line(stealAdjustAngle, shootFlowerDownShoot).constant(shootFlowerDownShoot);
    }


    public Path toFlowerSide() {
        return Paths.line(toFlowerSideStart, toFlowerSide).linear(toFlowerSideStart, toFlowerSide);
    }


    public Path toShootInGarden() {
        return Paths.curve(toShootInGardenStart, toShootInGardenControl1, toShootInGarden).linear(toShootInGardenStart, toShootInGarden);
    }


    public Path takeGarden() {
        return Paths.line(toShootInGarden, takeGarden).constant(takeGarden);
    }


    public Path toPark() {
        return Paths.curve(toParkStart, toParkControl1, toPark).linear(toParkStart, toPark);
    }
}