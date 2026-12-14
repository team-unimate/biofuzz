package org.firstinspires.ftc.teamcode.commands.shooting;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretMotor;

public class PreShootPose extends InstantCommand {
    public PreShootPose(TurretMotor turret, Shooter shooter, Pose shootPose) {
        super(() -> {
            turret.setPreShootPose(shootPose);
            shooter.setState(Shooter.State.DISTANCE);
        });
    }
}
