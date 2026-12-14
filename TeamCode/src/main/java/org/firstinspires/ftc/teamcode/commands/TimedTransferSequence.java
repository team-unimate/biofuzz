package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.commands.gate.GateClose;
import org.firstinspires.ftc.teamcode.commands.gate.GateOpen;
import org.firstinspires.ftc.teamcode.commands.intake.intakeOff;
import org.firstinspires.ftc.teamcode.commands.intake.intakeOn;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;

public class TimedTransferSequence extends SequentialCommandGroup {
    public static final long GATE_SETTLE_MS = 200;

    public TimedTransferSequence(Intake intake, Gate gate, long timeoutMs) {
        addCommands(
                new GateClose(gate),
                new WaitCommand(GATE_SETTLE_MS),
                new intakeOn(intake),
                new GateOpen(gate),
                new WaitCommand(timeoutMs),
                new intakeOff(intake),
                new GateClose(gate)
        );
        addRequirements(intake, gate);
    }
}
