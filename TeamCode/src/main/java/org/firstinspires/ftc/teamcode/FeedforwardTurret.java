

package org.firstinspires.ftc.teamcode;


import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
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
    public static double POWER_INCREMENT = 0.001;
    public static double TURRET_MOVEMENT = 0.05; // degrees
    public static double TURRET_ROTATE = 10.0; // degrees

    Turret turret;
    HyperTelemetry telem;
    GamepadEx gamepad;
    boolean measure;
    double leftPower;
    double rightPower;
    double startAngle;

    @Override
    public void init() {
        telem = new HyperTelemetry(telemetry);
        // tell it "auto=true" so it resets always
        turret = new Turret(hardwareMap, telem, null, true);
        gamepad = new GamepadEx(gamepad1);
    }

    public void start(){
        turret.start();
    }

    public void measuring() {
        // do left first
        if (Math.abs(turret.relativeAngle() - startAngle) > TURRET_MOVEMENT) {
            if (false){//rightPower == 0.0) {
                rightPower = -POWER_INCREMENT;
            } else {
                // done
                measure = false;
                turret.faceRobotAngle(turret.relativeAngle() - TURRET_ROTATE);
            }
        } else {
            if (rightPower == 0.0) {
                leftPower += POWER_INCREMENT;
                turret.turret.set(leftPower);
            } else {
                rightPower -= POWER_INCREMENT;
                turret.turret.set(rightPower);
            }
        }
    }

    public void checkButtons() {
        if (gamepad.wasJustPressed(GamepadKeys.Button.A)) {
            measure = true;
            leftPower = 0.0;
            rightPower = 0.0;
            startAngle = turret.relativeAngle();
        }
    }
    
    @Override
    public void loop() {
        // read stuff
        turret.readSensors(time);
        gamepad.readButtons();

        // log our stuff
        telem.logBoth("left", leftPower);
        telem.logBoth("right", rightPower);
        telem.logBoth("relative", Math.abs(turret.relativeAngle() - startAngle));
        telem.log("time", Math.abs(turret.relativeAngle() - startAngle));

        // do stuff
        if (measure) {
            measuring();
            turret.logTelemetry();
        } else {
            checkButtons();
            turret.periodic();
        }

        telem.logBoth("measure", measure);

	// update panels etc
	telem.update();
    }

}

