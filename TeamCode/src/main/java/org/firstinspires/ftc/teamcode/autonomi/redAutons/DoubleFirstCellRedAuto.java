package org.firstinspires.ftc.teamcode.autonomi.redAutons;

import static com.pedropathing.api.Paths.curve;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.commandSystem.Command;
import org.firstinspires.ftc.teamcode.commandSystem.InstantCommand;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

// Same as CompleteRedAuto, but after the garden it drives back to the shoot1 spot and shoots the first cell a
// second time (to make sure it tips) before going around to the other side.
// Poses and the shared paths come from CompleteRedAuto, so tuning them there changes this auto too.
@Autonomous(name = "Double First Cell Red Auto", group = "Red")
public class DoubleFirstCellRedAuto extends CompleteRedAuto {

    protected final Pose shoot1Again = shoot1;   // second first-cell shot from the same spot as the preload

    @Override
    protected Command autoRoutine() {
        return sequential(
                new InstantCommand(() -> shooter.setState(Shooter.CaseModes.SHOOT_GATE_CLOSED)),   // flywheels on for the whole auto
                move(shoot1(), 350),
                shootCommand(1076, 0, 0),   // preload shot, first cell
                move(garden(), 1850),
                move(backToShoot1()),
                shootCommand(1076, 0, 0),   // garden pollen, first cell again
                move(pt1Shoot2FromShoot1(), 1750),
                move(pt2Shoot2(), 1250),
                shootCommand(1161, 0, 0),
                armDown(),
                move(flower1(), 2000),
                move(shoot3(), 500),
                shootCommand(1161, 0, 0),
                armUp(),
                move(flower2(), 5000),
                move(shoot4(), 2000),
                shootCommand(1076, 0, 0),
                move(park(), ArmMove.UP)   // arm comes up while driving
        );
    }

    // garden driven in reverse: same curve, back to the shoot1 spot. Heading turns back by halfway, like garden().
    public Path backToShoot1() {
        return named("backToShoot1", curve(garden, gardenControl1, shoot1Again).linear(garden, shoot1Again, 0.5));
    }

    // Same way around the hive as pt1Shoot2, but starting from the shoot1 spot instead of the garden
    public Path pt1Shoot2FromShoot1() {
        return named("pt1Shoot2", curve(shoot1Again, pt1Shoot2Control1, pt1Shoot2).linear(shoot1Again, pt1Shoot2));
    }
}
