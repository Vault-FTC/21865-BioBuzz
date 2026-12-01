package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.LUT;
import org.firstinspires.ftc.teamcode.commandSystem.Subsystem;

public class Shooter extends Subsystem {
    public enum CaseModes {
        OFF, SHOOT, SHOOT_GATE_CLOSED, REVERSE, AUTO_SHOOT
    }

    private final DcMotorEx pollenShooter;
    private final Servo pollenGate;
    private final Intake intake;
    // Default flywheel target speeds for teleop and autonomous. Change them here to change them everywhere.
    public static final double POLLEN_SPEED = 1240;  //1300 // V3 value (was 1330 for shooting from the wall)
    // false: teleop shoots at POLLEN_SPEED from everywhere. true: teleop picks the speed from LUT.java based on
    // the distance to the cell it's aiming at. (The gamepad2 d-pad adjustment is added on top either way.)
    public static final boolean USE_LUT = true;
    private final LUT blueLeftLut = LUT.blueLeft();
    private final LUT blueRightLut = LUT.blueRight();
    // Gate servo positions. ShooterPIDTuner uses these too, so change them here only.
    public static final double POLLEN_GATE_CLOSED = 0.479;
    public static final double POLLEN_GATE_OPEN = 0.4983;

    // Bang-bang + PIDF. When the flywheel is far BELOW its target (spinning up, or the dip right after a shot) it
    // runs at full power to get back fast. Once it's close, the hub's PIDF (pollenPIDF) takes over and holds the
    // speed smoothly. It never bangs when the flywheel is too fast: the PIDF slows it down.
    //   Bang turns ON when the flywheel is more than BANG_ENTER_ERROR ticks/s below target,
    //   and OFF (back to PIDF) once it's less than BANG_EXIT_ERROR below. The gap between the two stops it
    //   flicking back and forth every loop. Make BANG_EXIT_ERROR bigger if it overshoots after a bang.
    // USE_BANG_BANG = false: plain PIDF, exactly like before.
    public static final boolean USE_BANG_BANG = true;
    public static final double BANG_ENTER_ERROR = 100;   // ticks/s below target
    public static final double BANG_EXIT_ERROR = 30;     // ticks/s below target
    public static final double BANG_POWER = 1.0;         // motor power while banging

    double pollenSpeed = POLLEN_SPEED;
    CaseModes currentMode = CaseModes.OFF;
    boolean manualGateOpen = false;
    boolean rumbleEnabled = true;   // teleop rumbles when the shooter is up to speed; autos turn this off
    boolean shootReady = false;   // latched once the flywheels reach speed in SHOOT; cleared when leaving SHOOT
    boolean bangActive = false;   // true while the bang-bang is driving the flywheel at full power
    DcMotor.RunMode motorMode = DcMotor.RunMode.RUN_USING_ENCODER;   // last mode written, so it's only changed when needed
    PIDFCoefficients pollenPIDF = new PIDFCoefficients(268.4, 0, 0, 14.233); //200, 0, 12.2 // V3 values (was 180, 0, 0, 12.46 for shooting from the wall at 1330)
    // last 211,0,0,12,47
    Gamepad gamepad1; //what is this?
    // 170.4, 14.233, 1240
    public Shooter(HardwareMap hardwareMap, Intake intake, Gamepad gamepad) {
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        pollenGate = hardwareMap.get(Servo.class, "pollenGate");
        this.intake = intake;
        pollenShooter.setDirection(DcMotorEx.Direction.REVERSE);
        pollenShooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pollenPIDF);
        gamepad1 = gamepad; //what is this?
    }

    /** In autonomous the command scheduler drives this; teleop calls {@link #update()} directly. */
    @Override
    public void periodic() {
        update();
    }

    public void update() {
        boolean gateOpen = false;
        switch(currentMode){
            case OFF:
                driveFlywheel(0);
                break;
            case SHOOT:
                driveFlywheel(pollenSpeed);
                //intake.setState(Intake.CaseModes.HALF_SPEED);
                // Once both flywheels have reached speed, stay in the firing state until SHOOT is exited,
                // even if the speed dips as balls pass through.
                if (!shootReady && getPollenShooterVelocity() >= pollenSpeed) {
                    shootReady = true;
                }
                if (shootReady) {
                    gateOpen = true;
                    intake.setState(Intake.CaseModes.SIXTY_PERCENT_SPEED);
                    if (rumbleEnabled) gamepad1.rumble(1000);
                }
                break;
            case AUTO_SHOOT:
                driveFlywheel(pollenSpeed);
                //intake.setState(Intake.CaseModes.HALF_SPEED);
                // Once both flywheels have reached speed, stay in the firing state until SHOOT is exited,
                // even if the speed dips as balls pass through.
                if (!shootReady && getPollenShooterVelocity() >= pollenSpeed) {
                    shootReady = true;
                }
                if (shootReady) {
                    gateOpen = true;
                    intake.setState(Intake.CaseModes.HALF_SPEED);
                    if (rumbleEnabled) gamepad1.rumble(1000);
                }
                break;
            case SHOOT_GATE_CLOSED:
                driveFlywheel(pollenSpeed);
                // doesn't touch the intake, so the driver keeps manual intake control
                break;
            case REVERSE:
                gateOpen = true;
                intake.setState(Intake.CaseModes.REVERSE);
                driveFlywheel(-900);
                break;
        }
        // The gates are written once per loop: open if the mode wants them open OR the driver is holding the manual override.
        if (gateOpen || manualGateOpen) {
            openGate();
        } else {
            closeGate();
        }
    }

    /**
     * Spins the flywheel toward target (ticks/s) with bang-bang + PIDF (see USE_BANG_BANG). Every place that sets
     * the flywheel speed goes through here.
     */
    private void driveFlywheel(double target) {
        if (USE_BANG_BANG && target > 0) {
            double error = target - getPollenShooterVelocity();   // positive = too slow
            if (!bangActive && error > BANG_ENTER_ERROR) bangActive = true;
            else if (bangActive && error < BANG_EXIT_ERROR) bangActive = false;
        } else {
            bangActive = false;   // stopping, reversing, or bang-bang turned off: always PIDF
        }

        if (bangActive) {
            // Raw power needs RUN_WITHOUT_ENCODER: in RUN_USING_ENCODER, setPower() is a speed request, not power.
            setMotorMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            pollenShooter.setPower(BANG_POWER);
        } else {
            setMotorMode(DcMotor.RunMode.RUN_USING_ENCODER);
            pollenShooter.setVelocity(target);
        }
    }

    // Changes the motor's run mode only when it's different, so we don't send a mode change to the hub every loop.
    private void setMotorMode(DcMotor.RunMode mode) {
        if (mode != motorMode) {
            pollenShooter.setMode(mode);
            motorMode = mode;
        }
    }

    /** True while bang-bang is running the flywheel at full power (for telemetry). */
    public boolean isBangActive() {
        return bangActive;
    }

    /** Turns the "up to speed" controller rumble on or off. On by default; autos turn this off. */
    public void setRumbleEnabled(boolean enabled) {
        rumbleEnabled = enabled;
    }

    /** Driver override: while true, the gates are held open regardless of the shooter mode or flywheel speed. */
    public void setManualGateOpen(boolean open) {
        manualGateOpen = open;
    }

    /** True once both flywheels have reached speed in SHOOT mode and the gates are open for feeding. */
    public boolean isShootReady() {
        return shootReady;
    }

    public void setState(CaseModes s) {
        if (s != CaseModes.SHOOT) shootReady = false;
        currentMode = s; //currentMode = s??? what does that mean??
    }
    /**
     * Flywheel speed from the lookup table (LUT.java) for a shot distanceIn inches from the cell.
     * blueRightTable picks the table: true = blue right cell (which is red's LEFT cell), false = blue left
     * cell (red's RIGHT cell). Each teleop works out which one from its own cell.
     */
    public double distanceToSpeed(double distanceIn, boolean blueRightTable) {
        return (blueRightTable ? blueRightLut : blueLeftLut).getSpeed(distanceIn);
    }
    /** Stores the target speeds without spinning the motors; update() applies them in the SHOOT modes. */
    public double getTargetPollenSpeed() {
        return pollenSpeed;
    }

    public void setTargetSpeed(double pollenSpeed){
        this.pollenSpeed = pollenSpeed;
    }
    public void setShooterSpeed(double pollenSpeed){
        this.pollenSpeed = pollenSpeed;
        driveFlywheel(pollenSpeed);
    }
//    public String telemetryUpdate() {
//        return "Servo Position: " + hood.getPosition() + " \n ShooterMode: " + currentMode
//                + " \n Shooter Speed: " + getShooterVelocity() + " \n " + "Target Speed/Vel: " + distance + ":" + speed;
//    }
    public double getPollenShooterVelocity()
    {
        return pollenShooter.getVelocity();
    }

    double degreesToPosition(double degrees) {
        return 0.15 + (degrees - 15) / (75 - 15) * (0.70 - 0.15);
    }
    public void closeGate() {
        pollenGate.setPosition(POLLEN_GATE_CLOSED);
    }
    public void openGate()  {
        pollenGate.setPosition(POLLEN_GATE_OPEN);
    }

}
