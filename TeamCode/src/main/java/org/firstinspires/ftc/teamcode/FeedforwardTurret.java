

package org.firstinspires.ftc.teamcode;


import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.controller.wpilibcontroller.SimpleMotorFeedforward;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.util.Timing;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;


import java.util.LinkedList;
import java.util.Timer;

@Configurable
@TeleOp(name = "Turret Feedforward Test")
public class FeedforwardTurret extends OpMode {
    public static double POWER_INCREMENT = 0.0001;
    public static double TURRET_MOVEMENT = 0.05; // degrees
    public static double TURRET_ROTATE = 10.0; // degrees
    double shootRpm = 2350;
    double nextAngle;

    Turret turret;
    Shooter shooter;
    Drive drive;
    HyperTelemetry telem;
    GamepadEx gamepad;
    boolean measure;
    double leftPower;
    double startAngle;
    VoltageSensor battery;

    @Override
    public void init() {
        telem = new HyperTelemetry(telemetry);
        // tell it "auto=true" so it resets always
        drive = new Drive(hardwareMap, true, true,false, telem);
        turret = new Turret(hardwareMap, telem, drive, true);
        shooter = new Shooter(hardwareMap, telem, battery);
        gamepad = new GamepadEx(gamepad1);

        CommandScheduler.getInstance().reset();
        CommandScheduler.getInstance().registerSubsystem(shooter);
        CommandScheduler.getInstance().registerSubsystem(turret);
        CommandScheduler.getInstance().registerSubsystem(drive);
    }

    public void start(){
        nextAngle = 90;
        turret.start();
    }

    public void measuring() {
        // do left first
        if (Math.abs(turret.relativeAngle(  ) - startAngle) > TURRET_MOVEMENT) {
            // done
            measure = false;
            nextAngle -= TURRET_ROTATE;
            turret.faceRobotAngle(nextAngle);
            turret.turret.set(0);
        } else {
            leftPower += POWER_INCREMENT;
            turret.turret.set(leftPower);
        }
    }

    public void checkButtons() {
        if (gamepad.wasJustPressed(GamepadKeys.Button.A)) {
            measure = true;
            leftPower = 0.0;
            startAngle = turret.relativeAngle();
        }
    }

    @Override
    public void loop() {
        // read stuff
        turret.readSensors(time);
        gamepad.readButtons();

        shooter.targetRpm = shootRpm;
        shooter.setRpm();

        // log our stuff
        telem.logBoth("left", leftPower);
        telem.logBoth("relative", Math.abs(turret.relativeAngle() - startAngle));
        telem.logBoth("angle", turret.relativeAngle());
        telem.log("time", Math.abs(turret.relativeAngle() - startAngle));

        // do stuff
        if (measure) {
            measuring();
            turret.logTelemetry();
        } else {
            checkButtons();
            CommandScheduler.getInstance().run();
        }

        telem.logBoth("measure", measure);

	// update panels etc
	telem.update();
    }

}

