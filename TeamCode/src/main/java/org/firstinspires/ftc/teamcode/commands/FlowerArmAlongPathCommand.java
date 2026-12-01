package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commandSystem.Command;
import org.firstinspires.ftc.teamcode.subsystems.FollowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Intake;

/**
 * Runs alongside a path: raises the flower arm when the path starts, then lowers it once the robot is downAt of the
 * way along that path (0.7 = 70%, the same 0-to-1 measure as a heading's .linear(start, end, 0.5)).
 *
 * <p>If the path ends before reaching downAt (for example it was cut short), the arm still comes down then. After
 * lowering, it waits downWaitMs so the arm has finished moving before the next step starts.
 */
public class FlowerArmAlongPathCommand extends Command {
    private final Intake intake;
    private final FollowerSubsystem follower;
    private final Path path;
    private final double downAt;
    private final double downWaitMs;

    private final ElapsedTime timer = new ElapsedTime();
    private boolean lowered;

    public FlowerArmAlongPathCommand(Intake intake, FollowerSubsystem follower, Path path, double downAt, double downWaitMs) {
        this.intake = intake;
        this.follower = follower;
        this.path = path;
        this.downAt = downAt;
        this.downWaitMs = downWaitMs;
    }

    @Override
    public void initialize() {
        intake.setFlowerArmUp(true);
        lowered = false;
        timer.reset();
    }

    @Override
    public void execute() {
        if (lowered) return;
        // Only trust the progress once the follower is actually on this path (not still reporting the last one)
        boolean onThisPath = follower.currentPath() == path;
        boolean farEnough = onThisPath && follower.pathProgress() >= downAt;
        boolean pathOver = timer.milliseconds() > 200 && !follower.isBusy();
        if (farEnough || pathOver) {
            intake.setFlowerArmUp(false);
            lowered = true;
            timer.reset();
        }
    }

    @Override
    public boolean isFinished() {
        return lowered && timer.milliseconds() >= downWaitMs;
    }
}
