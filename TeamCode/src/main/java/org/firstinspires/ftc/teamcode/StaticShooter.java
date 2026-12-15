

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


import java.util.LinkedList;
import java.util.Timer;

@Configurable
@TeleOp(name = "Static Shooter")
public class StaticShooter extends OpMode {
    Shooter shooter;
    HyperTelemetry telem;
    VoltageSensor battery;
    
    @Override
    public void init() {
        CommandScheduler.getInstance().reset();
	
	telem = new HyperTelemetry(telemetry);
        battery = hardwareMap.voltageSensor.get("Control Hub");
	shooter = new Shooter(hardwareMap, telem, battery);
        shooter.motor.setInverted(true); // for undershooter
        CommandScheduler.getInstance().registerSubsystem(shooter);
    }

    @Override
    public void start() {
    }
    
    @Override
    public void loop() {
	// not "readSensors()" for shooter -- fixme?
	shooter.setRpm();
        CommandScheduler.getInstance().run();
	telem.logBoth("data", 123);
	telem.update();
    }

}

