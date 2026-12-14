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
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.commands.IntakeFlower.IntakeFlowerDown;
import org.firstinspires.ftc.teamcode.commands.IntakeFlower.IntakeFlowerUp;
import org.firstinspires.ftc.teamcode.commands.TimedTransferSequence;
import org.firstinspires.ftc.teamcode.commands.TransferSequence;
import org.firstinspires.ftc.teamcode.commands.shooting.ClearPreShootPose;
import org.firstinspires.ftc.teamcode.commands.shooting.PreShootPose;
import org.firstinspires.ftc.teamcode.commands.path.WaitForPathProgress;
import org.firstinspires.ftc.teamcode.commands.intake.intakeOff;
import org.firstinspires.ftc.teamcode.commands.intake.intakeOn;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.indicator.Indicator;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.intakeFlower.IntakeFlower;
import org.firstinspires.ftc.teamcode.subsystems.pollensensor.PollenSensor;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretHistory;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretMotor;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretMotorConstants;
import org.firstinspires.ftc.teamcode.util.PosePersistency;
import org.firstinspires.ftc.teamcode.vision.Limelight;

@Autonomous(name = "fullSoloShootAndPark", group = "Autonomous")
public class fullSoloShootAndPark extends CommandOpMode {
    public static double FLOWER_DOWN_AT = 0.6;

    private Follower follower;
    private Intake intake;
    private IntakeFlower flower;
    private Gate gate;
    private PollenSensor pollenSensor;
    private Indicator indicator;
    private Shooter shooter;
    private TurretMotor turret;
    private Limelight limelight;

    private Pose start;
    private Pose initToGarden;
    private Pose gardenAdjustAngleStart;
    private Pose gardenAdjustAngle;
    private Pose gardenToFlower1Start;
    private Pose gardenToFlower1;
    private Pose gardenToFlower1Control1;
    private Pose gardenToFlower1Control2;
    private Pose collectFlower1;
    private Pose flower1AdjustAngleStart;
    private Pose flower1AdjustAngle;
    private Pose flower1ToFlower2;
    private Pose flower1ToFlower2Control1;
    private Pose collectFlower2;
    private Pose flowerToShoot;
    private Pose flowerToShootControl1;
    private Pose shootToPark;

    private void buildPoses() {
        PoseFactory poseFactory = PoseFactory.degrees();
        start = poseFactory.of(86.7, 133.8, 0);
        initToGarden = poseFactory.of(134.264, 118.0044, 90);
        gardenAdjustAngleStart = poseFactory.of(134.264, 118.0044, 90);
        gardenAdjustAngle = poseFactory.of(135, 131, 97);
        gardenToFlower1Start = poseFactory.of(135.7929, 134.5423, 90);
        gardenToFlower1 = poseFactory.of(98, 22.9956, -96);
        gardenToFlower1Control1 = poseFactory.of(120.6679, 97.7985, 0);
        gardenToFlower1Control2 = poseFactory.of(121.0694, 48.7266, 0);
        collectFlower1 = poseFactory.of(95, 13.7, -90);
        flower1AdjustAngleStart = poseFactory.of(94.0364, 8.8563, -90);
        flower1AdjustAngle = poseFactory.of(104.7053, 23.0347, 90);
        flower1ToFlower2 = poseFactory.of(126.011, 94.4989, -1.9591);
        flower1ToFlower2Control1 = poseFactory.of(106.1536, 95.1607, 0);
        collectFlower2 = poseFactory.of(130, 94.16, 0);
        flowerToShoot = poseFactory.of(104.4204, 22.3074, 0);
        flowerToShootControl1 = poseFactory.of(108.9408, 87.2789, 0);
        shootToPark = poseFactory.of(132, 40.192, -2.0323);

    }

    public Command autoRoutine() {
        return new SequentialCommandGroup(
                new WaitUntilCommand(() -> turret.isAimed() && shooter.flywheelReady()).withTimeout(AIM_TIMEOUT_MS),
                new TransferSequence(intake, gate),
                new PreShootPose(turret, shooter, gardenToFlower1),
                new intakeOn(intake),
                new FollowPathCommand(follower, initToGarden()),
                new intakeOn(intake),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, gardenAdjustAngle()),
                        new WaitCommand(1500)
                ),
                new intakeOn(intake),
                new FollowPathCommand(follower, gardenToFlower1()),
                new IntakeFlowerDown(flower),
                new ClearPreShootPose(turret),
                new TransferSequence(intake, gate),
                new PreShootPose(turret, shooter, collectFlower1),
                new intakeOn(intake),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, collectFlower1()),
                        new WaitCommand(1500)
                ),
                new ClearPreShootPose(turret),
                new TimedTransferSequence(intake, gate, 2000),
                new PreShootPose(turret, shooter, flowerToShoot),
                new intakeOn(intake),
                new FollowPathCommand(follower, flower1AdjustAngle()),
                new intakeOn(intake),
                new IntakeFlowerUp(flower),
                new ParallelCommandGroup(
                        new FollowPathCommand(follower, flower1ToFlower2()),
                        new SequentialCommandGroup(
                                new WaitForPathProgress(follower, 0.25),
                                new IntakeFlowerDown(flower)
                        )
                ),
                new ParallelRaceGroup(
                        new FollowPathCommand(follower, collectFlower2()),
                        new WaitCommand(2000)
                ),
                new ParallelCommandGroup(
                        new FollowPathCommand(follower, flowerToShoot()),
                        new SequentialCommandGroup(
                                new WaitForPathProgress(follower, 0.2),
                                new IntakeFlowerUp(flower)
                        )
                ),
                new ClearPreShootPose(turret),
                new TransferSequence(intake, gate),

                new FollowPathCommand(follower, shootToPark())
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
        gate.setState(Gate.State.CLOSED);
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

    @Override
    public void end() {
        intake.setState(Intake.State.OFF);
        flower.setState(IntakeFlower.State.UP);
        PosePersistency.savePose(follower.pose());
    }

    public Path initToGarden() {
        return Paths.line(start, initToGarden).linear(start, initToGarden);
    }

    public Path gardenAdjustAngle() {
        return Paths.line(gardenAdjustAngleStart, gardenAdjustAngle).linear(gardenAdjustAngleStart, gardenAdjustAngle);
    }

    public Path gardenToFlower1() {
        return Paths.curve(gardenToFlower1Start, gardenToFlower1Control1, gardenToFlower1Control2, gardenToFlower1)
                .linear(gardenToFlower1Start, gardenToFlower1);
    }

    public Path collectFlower1() {
        return Paths.line(gardenToFlower1, collectFlower1).constant(collectFlower1);
    }

    public Path flower1AdjustAngle() {
        return Paths.line(flower1AdjustAngleStart, flower1AdjustAngle).linear(flower1AdjustAngleStart, flower1AdjustAngle);
    }

    public Path flower1ToFlower2() {
        return Paths.curve(flower1AdjustAngle, flower1ToFlower2Control1, flower1ToFlower2).tangent();
    }

    public Path collectFlower2() {
        return Paths.line(flower1ToFlower2, collectFlower2).constant(collectFlower2);
    }

    public Path flowerToShoot() {
        return Paths.curve(collectFlower2, flowerToShootControl1, flowerToShoot).reverseTangent();
    }

    public Path shootToPark() {
        return Paths.line(flowerToShoot, shootToPark).reverseTangent();
    }
}
