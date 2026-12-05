package org.firstinspires.ftc.teamcode.commands.shooting;

import com.seattlesolvers.solverslib.command.InstantCommand;

import org.firstinspires.ftc.teamcode.subsystems.turretmotor.TurretMotor;

public class ClearPreShootPose extends InstantCommand {
    public ClearPreShootPose(TurretMotor turret) {
        super(turret::clearPreShootPose);
    }
}
