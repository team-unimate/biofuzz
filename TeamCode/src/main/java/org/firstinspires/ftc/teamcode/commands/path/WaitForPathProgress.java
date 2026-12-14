package org.firstinspires.ftc.teamcode.commands.path;

import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.CommandBase;

public class WaitForPathProgress extends CommandBase {
    private final Follower follower;
    private final double fraction;
    private boolean armed;

    public WaitForPathProgress(Follower follower, double fraction) {
        this.follower = follower;
        this.fraction = fraction;
    }

    @Override
    public void initialize() {
        armed = false;
    }

    @Override
    public void execute() {
        if (follower.isBusy() && follower.completion() < fraction) armed = true;
    }

    @Override
    public boolean isFinished() {
        return armed && (follower.completion() >= fraction || !follower.isBusy());
    }
}
