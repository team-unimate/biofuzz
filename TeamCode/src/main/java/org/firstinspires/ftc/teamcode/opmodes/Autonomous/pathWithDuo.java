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

import org.firstinspires.ftc.teamcode.commands.TransferSequence;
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
import com.pedropathing.api.PoseFactory;

@Autonomous(name = "pathWithDuo", group = "Autonomous")
public class pathWithDuo extends CommandOpMode {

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
    private Pose takeGarden;
    private Pose gardenToFlowerSideStart;
    private Pose gardenToFlowerSide;
    private Pose gardenToFlowerSideControl1;
    private Pose takeFlowerSide;
    private Pose flowerSideToParkStart;
    private Pose flowerSideToPark;
    private Pose flowerSideToParkControl1;

    private void buildPoses() {
         /*start = PoseFactory.of(86.7, 133.8, 0);
         initToGarden = PoseFactory.of(134.264, 118.0044, 90);
         takeGarden = PoseFactory.of(134.7942, 133.3815, 90);
         gardenToFlowerSideStart = PoseFactory.of(134.7942, 133.3815, 90);
         gardenToFlowerSide = PoseFactory.of(126.011, 94.4989, 0);
         gardenToFlowerSideControl1 = PoseFactory.of(106.1536, 95.1607, 0);
         takeFlowerSide = PoseFactory.of(132.2338, 94.5716, 0);
         flowerSideToParkStart = PoseFactory.of(132.2338, 94.5716, 0);
         flowerSideToPark = PoseFactory.of(132.1353, 50.4769, -90);
         flowerSideToParkControl1 = PoseFactory.of(122.3389, 93.1011, 0);*/
    }

    public Command autoRoutine() {
        return new SequentialCommandGroup(
                new WaitUntilCommand(() -> turret.isAimed() && shooter.flywheelReady()).withTimeout(AIM_TIMEOUT_MS),
                new WaitCommand(5000),
                new TransferSequence(intake, gate),
                //new FollowPathCommand(follower, shootToWait()),
                new WaitCommand(10000)
                //new FollowPathCommand(follower, path2())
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

    @Override
    public void end() {
        intake.setState(Intake.State.OFF);
        flower.setState(IntakeFlower.State.UP);
        PosePersistency.savePose(follower.pose());
    }
    /*
    public Path shootToWait() {
        return Paths.curve(start, shootToWaitControl1, shootToWait).linear(start, shootToWait);
    }

    public Path path2() {
        return Paths.line(shootToWait, point2).constant(point2);
    }*/
}