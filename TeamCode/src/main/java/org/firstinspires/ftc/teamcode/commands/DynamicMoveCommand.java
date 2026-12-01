package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.commandSystem.Command;
import org.firstinspires.ftc.teamcode.subsystems.FollowerSubsystem;

import java.util.function.Function;

/**
 * Like FollowPathCommand, but the path is built when this command STARTS, from wherever the robot actually is at
 * that moment, instead of being built before the match.
 *
 * <p>Why: a normal move(path) builds its path in autoRoutine(), before the robot has moved at all, so the path has to
 * start from a pose you typed in. After something unpredictable (like chasing pollen) the robot could be anywhere,
 * so the next path has to start from its real position.
 *
 * <p>How it's used (once it's filled in):
 * <pre>
 *   new DynamicMoveCommand(follower, "toShoot", from -> line(from, shoot4).linear(from, shoot4))
 * </pre>
 * "from -> ..." is a lambda: a small function. The command calls it in initialize() and passes in the robot's
 * current pose as "from"; the function returns the path to drive.
 */
public class DynamicMoveCommand extends Command {

    // ---------------------------------------------------------------------------------------------
    // FIELDS: what this command needs to remember.
    // Look at FollowPathCommand: it keeps the follower, the path and a name. This one is the same, except it
    // keeps the RECIPE for a path (pathBuilder) instead of a finished path, plus the path once it's been built.
    // ---------------------------------------------------------------------------------------------
    private final FollowerSubsystem follower;
    private final String name;
    private final Function<Pose, Path> pathBuilder;   // gets the current pose, gives back a path
    private Path path;                                // built in initialize(), so not final

    // ---------------------------------------------------------------------------------------------
    // CONSTRUCTOR: runs once, when autoRoutine() builds the route (before the match starts).

    // TODO: save the three arguments into the fields above.
    // TODO: tell the scheduler this command uses the drivetrain. Look at the last line of FollowPathCommand's
    //       constructor; it's the same line here.
    // ---------------------------------------------------------------------------------------------
    public DynamicMoveCommand(FollowerSubsystem follower, String name, Function<Pose, Path> pathBuilder) {
        this.follower = follower;
        this.name = name;
        this.pathBuilder = pathBuilder;
        addRequirements(follower);
    }

    // ---------------------------------------------------------------------------------------------
    // initialize(): runs once, the moment this step starts in the auto. This is the important part.
    // TODO 1: get the robot's current pose from the follower (FollowerSubsystem has a method for it).
    // TODO 2: build the path: call pathBuilder.apply(...) with that pose, and store the result in the path field.
    // TODO 3: do the same two things FollowPathCommand.initialize() does (set the name for telemetry, start
    //         following the path).
    // ---------------------------------------------------------------------------------------------
    @Override
    public void initialize() {
        Pose pose = follower.getPose();
        path = pathBuilder.apply(pose);
        follower.setCurrentPathName(name);
        follower.follow(path);
    }

    // ---------------------------------------------------------------------------------------------
    // execute(): runs every loop while the command is running.
    // Nothing needed: FollowerSubsystem.periodic() already updates the follower every loop.
    // (It has to be here anyway, because execute() is abstract in Command.)
    // ---------------------------------------------------------------------------------------------
    @Override
    public void execute() {
    }

    // ---------------------------------------------------------------------------------------------
    // isFinished(): checked every loop. Return true when the command is done.
    // TODO: done when the follower is no longer busy. Same as FollowPathCommand.
    // ---------------------------------------------------------------------------------------------
    @Override
    public boolean isFinished() {
        return !follower.isBusy();   // TODO replace this
    }

    // ---------------------------------------------------------------------------------------------
    // end(interrupted): runs once when the command stops. interrupted is true if it was cut off (e.g. by the
    // universal timeout) instead of finishing normally.
    // TODO: same as FollowPathCommand.end(): stop the robot if interrupted, and update the telemetry name.
    // ---------------------------------------------------------------------------------------------
    @Override
    public void end(boolean interrupted) {
        if (interrupted) follower.stop();
        follower.setCurrentPathName(name + (interrupted ? " (stopped) " : " (done)"));
    }
}
