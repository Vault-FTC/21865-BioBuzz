package org.firstinspires.ftc.teamcode.autonomi.blueAutons;

import static com.pedropathing.api.Paths.curve;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.commandSystem.Command;
import org.firstinspires.ftc.teamcode.commandSystem.InstantCommand;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

// Same route as CompleteBlueAuto up to flower 2, but the last shot is NOT taken back at the first shoot spot.
// After flower 2 it drives back to the shoot3 spot, so all 3 shots after the preload go into the same (tipped)
// cell, then parks from there.
// Poses and the shared paths come from CompleteBlueAuto, so tuning them there changes this auto too.
@Autonomous(name = "Triple Shot Blue Auto", group = "Blue")
public class TripleShotBlueAuto extends CompleteBlueAuto {

    protected final Pose shoot4Tipped = shoot3;   // last shot from the same spot as shoot3
    protected final Pose parkFromShoot4Control1 = poseFactory.of(82, 30, 0);

    @Override
    protected Command autoRoutine() {
        return sequential(
                new InstantCommand(() -> shooter.setState(Shooter.CaseModes.SHOOT_GATE_CLOSED)),   // flywheels on for the whole auto
                move(shoot1(), 350),
                shootCommand(),   // preload shot
                move(garden(), 2000),
                move(pt1Shoot2(), 1750),
                move(pt2Shoot2(), 1250),
                shootCommand(),   // shot 1 of 3 into the tipped cell
                armDown(),
                move(flower1(), 2000),
                jiggle(flower1),   // rock on the flower so the intake gets the rest
                move(shoot3(), 500),
                shootCommand(),   // shot 2 of 3
                move(flower2(), 5750),   // arm stays down from flower 1
                jiggle(flower2),
                withStepTimeout(move(shoot4Tipped(), 2000), 5750),   // long drive back, so it gets the same timeout as flower2
                shootCommand(),   // shot 3 of 3
                move(parkFromTipped(), ArmMove.UP)   // arm comes up while driving
        );
    }

    // flower2 driven in reverse: same curve, control points in the opposite order
    public Path shoot4Tipped() {
        return named("shoot4Tipped", curve(flower2, flower2Control3, flower2Control2, flower2Control1, shoot4Tipped).linear(flower2, shoot4Tipped));
    }

    public Path parkFromTipped() {
        return named("park", curve(shoot4Tipped, parkFromShoot4Control1, park).linear(shoot4Tipped, park));
    }
}
