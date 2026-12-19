package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.util.InterpLUT;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Configurable
public class Turret extends SubsystemBase {
    HyperTelemetry telem;
    Drive drive;
    CRServo turret;
    DcMotor melonEncoder;
    public static double HARD_RESET_POWER = -0.3;
    double blockedSamples = 0;
    double clearSamples = 0;
    boolean turretStopped;
    public static double DEBOUNCE_TURRET_SAMPLES = 4;
    double previousTicks = 32000;
    boolean turretReseting = false;
    public PIDController control;
    public static double turretP = 0.006; //turret tuned dec 5
    public static double turretI = 0.01;
    public static double turretD = 0.0003;

    // from static / manual tests, looking at telemetry data:
    // 0.10385 starts barely moving it from middle-ish
    // 0.1154 starts barely moving it from different spot
    // -0.1552 starts barely moving it from other-90

    public static double FRICTION_BOOST_THRESHOLD = 0.0001;
    public static double ALIGNMENT_TOLERANCE = 4.0; // degrees (for "isReady")
    public static double MANUAL_DIVISOR = 5;
    public static double overridePower = 0.0;
    public static double TOLERANCE = 0.75; // degrees
    public static double DEBUG_TARGET = 0.0;

    // there is a weird physical issues around the middle...compensate in software!
    public static double MIDDLE_RANGE = 20.0; // degrees
    public static double MIDDLE_DISCOUNT = 0.04; // how much F to subtract
    // todo for league tournament: figure out an "F" value for every 10 degrees around the turret
    // with a custom op-mode

    double servoPower;
    double turretAngle;
    double previousAngle;
    double previousVelocity;
    double turretVelocity;
    double turretAcceleration;
    public static final double GEAR_RATIO = 0.4231;
    private static final double TICKS_PER_REV =  4096;
    double time;
    double error;
    double ticksMoved;
    double encoderRevs;
    public static double START_ANGLE = 90;
    double operatorOffset;
    double OPERATOR_INCREMENT = 2;
    public enum Mode {Auto, Manual}
    public Mode mode = Mode.Auto;
    double manualPower;
    InterpLUT turretFriction;
    public Turret(HardwareMap hardwareMap, HyperTelemetry telem, Drive drive, boolean isAuto){
        this.telem = telem;
        this.drive = drive;
        turret = new CRServo(hardwareMap, "turret"); // servo port 0 on expansion
        control = new PIDController(turretP, turretI, turretD);
        melonEncoder = hardwareMap.get(DcMotor.class, "fl");//reuse drivetrain motor encoder wire. Port 0 expansion hub
        if(isAuto || !OpmodeStorage.autoRan){
            melonEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }
        melonEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretFriction = new InterpLUT();
        turretFriction.add(90, 0.064);
        turretFriction.add(80, 0.067);
        turretFriction.add(70, 0.066);
        turretFriction.add(60, 0.064);
        turretFriction.add(50, 0.042);
        turretFriction.add(40, 0.066);
        turretFriction.add(30, 0.067);
        turretFriction.add(20, 0.066);
        turretFriction.add(10, 0.002);
        turretFriction.add(0, 0.064);
        turretFriction.add(-10, 0.067);
        turretFriction.add(-20, 0.068);
        turretFriction.add(-30, 0.09);
        turretFriction.add(-40, 0.093);
        turretFriction.add(-50, 0.093);
        turretFriction.add(-60, 0.074);
        turretFriction.add(-70, 0.087);
        turretFriction.add(-80, 0.008);
        turretFriction.add(-90, 0.08);
        turretFriction.add(-100, 0.077);
        turretFriction.add(-110, 0.075);
        turretFriction.add(-120, 0.079);
        turretFriction.add(-130, 0.068);
        turretFriction.add(-140, 0.087);
        turretFriction.add(-150, 0.064);
        turretFriction.add(-160, 0.07);
        turretFriction.add(-170, 0.068);
    }

    public void start(){
        mode = Mode.Auto;
        control.setSetPoint(START_ANGLE);
    }
    public boolean isReady() {
	return (Math.abs(error) < ALIGNMENT_TOLERANCE);
    }
    public void faceRobotAngle(double angle) {
        // we have asymmetric angles: left / positive is +90, right / negative can go 180 (or more)
        if (angle < -180) angle = -180;
        if (angle > 90) angle = 90;
        double targetHeading = angle + operatorOffset;
        control.setSetPoint(targetHeading);
    }

    public double relativeTargetAngle() {
        return control.getSetPoint();
    }

    public double relativeAngle() {
        return turretAngle;
    }

    public void faceFieldAngle(double fieldAngleDeg) {
        double robotHeading = Math.toDegrees(drive.getPosition().heading());
        double robotRelative = fieldAngleDeg - robotHeading;

        // Reuse existing robot-relative method
        faceRobotAngle(robotRelative);
    }

    public void plusOperatorTweak(){
        operatorOffset += OPERATOR_INCREMENT;
    }

    public void minusOperatorTweak(){
        operatorOffset -= OPERATOR_INCREMENT;
    }

    public void reset() {
        turretAngle = START_ANGLE;
        control.setSetPoint(START_ANGLE);
        melonEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        melonEncoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void turretAutomatedReset() {
        boolean moving = (ticksMoved > previousTicks);
        if (!moving){
            blockedSamples ++;
            clearSamples = 0;
            if (blockedSamples > DEBOUNCE_TURRET_SAMPLES){
                turretStopped = true;
            }
        }
        else{
            clearSamples ++;
            blockedSamples = 0;
            if(clearSamples > DEBOUNCE_TURRET_SAMPLES) {
                turretStopped = false;
            }
        }
        previousTicks = ticksMoved;
        if(turretStopped){
            servoPower = 0;
            reset();
            turretReseting = false;
        }
    }

    public void turretHardReset(){
        turretReseting = true;
        servoPower = HARD_RESET_POWER;
    }

    // called from RobotBaseOp
    public void readSensors(double time) {
        double timeDiff = time - this.time;
        this.time = time;
        ticksMoved = -melonEncoder.getCurrentPosition();
        encoderRevs = ticksMoved / TICKS_PER_REV;
        previousAngle = turretAngle;
        turretAngle = START_ANGLE + encoderRevs * 360 * GEAR_RATIO;
        double angleDiff = turretAngle - previousAngle;
        previousVelocity = turretVelocity;
        if (timeDiff > 0.0) {
            turretVelocity = angleDiff / timeDiff;
        } else {
            turretVelocity = 0.0;
        }
        double velocityDiff = turretVelocity - previousVelocity;
        if (velocityDiff > 0.0) {
            turretAcceleration = velocityDiff / timeDiff;
        } else {
            turretAcceleration = 0.0;
        }
    }

    @Override
    public void periodic(){
        if (DEBUG_TARGET != 0.0) {
            faceRobotAngle(DEBUG_TARGET);
            DEBUG_TARGET = 0.0;
        }
        control.setPID(turretP, turretI, turretD);
        control.setTolerance(TOLERANCE);

        if (!turretReseting) {
            error = control.getSetPoint() - turretAngle;
            if (mode == Mode.Manual) {
                // operator is in total control
                servoPower = manualPower;
            } else {
                servoPower = -control.calculate(turretAngle);

                // we just want a simple "static friction" style F and our
                // setpoint is always 0 so the solverslib one doesn't do the
                // right thing.
                if (Math.abs(servoPower) > FRICTION_BOOST_THRESHOLD && !control.atSetPoint()) {
                    // okay so there's something very weird, and we
                    // believe physical, about when the turret faces
                    // "more or less forward" so we use a smaller F in
                    // that case
                    double f = turretFriction.get(turretAngle);
                    servoPower += Math.signum(servoPower) * f;
                }
            }
        } else {
            turretAutomatedReset();
        }
        
        if (overridePower != 0) servoPower = overridePower;

        // clamp powers between -1 and +1
        if (servoPower > 1.0) servoPower = 1.0;
        if (servoPower < -1.0) servoPower = -1.0;

        // additionally: if we're trying to move "the wrong way" past
        // a soft limit, stop it
        // we use positive servo power to move towards NEGATIVE angles
	if (servoPower > 0.0 && turretAngle < -190) {
	    servoPower = 0.0;
	}
	if (servoPower < 0.0 && turretAngle > 100) {
	    servoPower = 0.0;
	}
        turret.set(servoPower);

        logTelemetry();
    }

    public void logTelemetry() {
        telem.log("turret-angle", turretAngle);
        //telem.log("turret-target", targetHeading);
        telem.log("turret-target", control.getSetPoint());
        telem.log("turret-error", error);
        telem.log("turret-power", servoPower);
        telem.log("turret-operator-offset", operatorOffset);
        telem.log("turret-velocity", turretVelocity);
        telem.log("turret-accel", turretAcceleration);
    }

    public class HumanInputs extends CommandBase {
        GamepadEx operator;
        public HumanInputs(GamepadEx operator) {
            this.operator = operator;
            addRequirements(Turret.this);
        }

        @Override
        public void execute() {
            manualPower = operator.getLeftX() / MANUAL_DIVISOR;
            if (operator.isDown(GamepadKeys.Button.LEFT_STICK_BUTTON)){
                mode = Mode.Manual;
            }
            else{
                if (mode == Mode.Manual){
                    mode = Mode.Auto;
                    reset();
                }
            }
        }
    }
}
