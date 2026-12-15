package org.firstinspires.ftc.teamcode;

import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.drivebase.MecanumDrive;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.controllers.Controller;

@Configurable
public class Drive extends SubsystemBase {
    public static double MAX_SPEED = 0.67;
    public static double TURBO_SPEED = 1.0;

    boolean turbo = false;
    MecanumDrive drivebase;
    GoBildaPinpointDriver pinpoint;
    Follower follower;
    DrivePowers powers;

    public Pose currentPosition;

    boolean isRedAlliance;
    boolean isAuto;
    boolean isPanic;

    double strafe;
    double forward;
    double turn;
    double lateral;
    PIDController headingLock;
    public static double HEADING_P = 0;
    public static double HEADING_I = 0;
    public static double HEADING_D = 0;
    boolean driverTurn = false;
    double targetAngle = Math.toRadians(180);
    HyperTelemetry telem;

    MotorEx motor_fl;
    MotorEx motor_fr;
    MotorEx motor_bl;
    MotorEx motor_br;

    double xOffset = 8.124; //from side edge to center of the robot. Nov 11 2026
    double yOffset = 8.649; //from top edge to center of the robot, not including crash bar. Nov 11 2026
    double previousTime=0;
    Pose previousPosition=null;
    double presentTime=0;
    double velocityX=0;
    double velocityY=0;
    double currentVelocity=0;
    double previousVelocity=0;
    double acceleration=0;
    double previousdt =0;
    double averagedt= 0;
    double dv;
    double tangentialVelocity;
    public Drive(HardwareMap hardwareMap, boolean isRedAlliance, boolean isAuto, boolean isPanic, HyperTelemetry telem) {
        this.isRedAlliance = isRedAlliance;
        this.isAuto = isAuto;
        this.telem = telem;

        motor_fl = new MotorEx(hardwareMap, "fl", Motor.GoBILDA.RPM_435); //port 0
        motor_fr = new MotorEx(hardwareMap, "fr", Motor.GoBILDA.RPM_435); //port 1
        motor_bl = new MotorEx(hardwareMap, "bl", Motor.GoBILDA.RPM_435); //port 2
        motor_br = new MotorEx(hardwareMap, "br", Motor.GoBILDA.RPM_435); //port 3
        motor_fr.setInverted(true);
        motor_br.setInverted(true);
        drivebase = new MecanumDrive(false, motor_fl, motor_fr, motor_bl, motor_br);

        // configure odometry sensor
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Offsets from Nov 11 2026
        pinpoint.setOffsets(6.5131, 0.97, DistanceUnit.INCH); // Note: Y is forward, X is right.
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED,
				      GoBildaPinpointDriver.EncoderDirection.FORWARD); //These have to match what is in Constants

        follower = Constants.create(hardwareMap);
	//  headingLock = Constants.foresightConfig.headingFeedback.get();
        headingLock = new PIDController(HEADING_P, HEADING_I, HEADING_D);
        pinpoint.resetPosAndIMU();
    }

    public void reset() {
        pinpoint.resetPosAndIMU();
    }

    public void stop() {
        drivebase.stop();
    }

    public Pose getPosition() {
        return currentPosition;
    }
    public double getVelocity(){
        return currentVelocity;
    }
    public double blueXToRedX(double x){
        x = -x + 141;
        return x;
    }
    public double blueYToRedY(double y){
        y = -y + 141;
        return y;
    }
    public double blueHeadingToRedHeading(double heading){
        heading += 180;
        heading %= 360;
        return heading;
    }
    public static double wrapAngle(double angleError) {
        angleError %= 360; // limit angle between -360 and +360
        if (angleError > 180)
            angleError -= 360;
        else if (angleError <= -180)
            angleError += 360;
        return angleError;
    }
    public void resetHeading(double heading){
        follower.setHeading(Math.toRadians(heading));
    }
    public void cornerReset(){
        int angleFaced;
        if (currentPosition.heading() < 135 && currentPosition.heading() > 45){
            angleFaced = 0;
        } else if(currentPosition.heading() < 45 && currentPosition.heading() > 315){
            angleFaced = 1;
        } else if(currentPosition.heading() < 225 && currentPosition.heading() > 315){
            angleFaced = 2;
        } else{
            angleFaced = 3;
        }

        if (currentPosition.y() > 70.75){
            if (currentPosition.x() < 70.75){
              //  top left
                if (angleFaced == 0){
                    follower.setPose(new Pose(8.124, 130.817));
                   //facing north
                } else if (angleFaced == 1){
                    follower.setPose(new Pose(8.649, 133.376));
                    //facing east
                } else if (angleFaced == 2){
                    follower.setPose(new Pose(8.124, 132.851));
                    //facing south
                } else{
                    follower.setPose(new Pose(11.313, 133.376));
                    //facing west
                }

            } else{
                // top right
                if (angleFaced == 0){
                    follower.setPose(new Pose(133.376, 130.187));
                    //facing north
                } else if (angleFaced == 1){
                    follower.setPose(new Pose(130.187, 133.376));
                    //facing east
                } else if (angleFaced == 2){
                    follower.setPose(new Pose(130.187, 133.376));
                    //facing south
                } else{
                    follower.setPose(new Pose(132.851, 133.376));
                    //facing west
                }
            }
        }
        else {
            if (currentPosition.x() < 70.75){
                //bottom left
                if (angleFaced == 0){
                    follower.setPose(new Pose(8.124,8.649));
                    //facing north
                } else if (angleFaced == 1){
                    follower.setPose(new Pose(8.649,8.124));
                    //facing east
                } else if (angleFaced == 2){
                    follower.setPose(new Pose(8.124, 11.313));
                    //facing south
                } else{
                    follower.setPose(new Pose(11.313, 8.124));
                    //facing west
                }
            } else{
               // bottom right
                if (angleFaced == 0){
                    follower.setPose(new Pose(133.376, 8.649));
                    //facing north
                } else if (angleFaced == 1){
                    follower.setPose(new Pose(130.187, 8.124));
                    //facing east
                } else if (angleFaced == 2){
                    follower.setPose(new Pose(133.376, 11.313));
                    //facing south
                } else{
                    follower.setPose(new Pose(132.851, 8.124));
                    //facing west
                }
            }

        }
    }

    // all interaction with gamepads should go through this inner class
    public class HumanInputs extends CommandBase {
        GamepadEx driver;

        public HumanInputs(GamepadEx driver) {
            this.driver = driver;
            addRequirements(Drive.this);

        }

        @Override
        public void execute() {
            // Run wheels in POV mode: use the Right stick to go forward & strafe, the Left stick to rotate left & right.
	    strafe = driver.getRightX();
	    forward = -driver.getRightY();

            if (Math.abs(driver.getLeftX()) > 0.1){
                driverTurn = true;
            }
            else{
                driverTurn = false;
            }
            turn = driver.getLeftX();

            if (driver.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.5){
                turbo = true;
            } else{
                turbo = false;
            }
        }
    }

    // called ONCE, before any driver or robot inputs
    public void readSensors(double time) {
        // Get the latest pose, which includes the x and y coordinates, plus the heading angle
        pinpoint.update();
        follower.localizer.update();
        currentPosition = follower.pose();

	// this is slow and not part of bulk reads so we don't want to
	// do it all the time
	if (RobotBaseOp.MEASURE_AMPS) {
	    telem.log("fl-power", ((DcMotorEx)motor_fl.motor).getCurrent(CurrentUnit.MILLIAMPS));
	    telem.log("fr-power", ((DcMotorEx)motor_fr.motor).getCurrent(CurrentUnit.MILLIAMPS));
	    telem.log("bl-power", ((DcMotorEx)motor_bl.motor).getCurrent(CurrentUnit.MILLIAMPS));
	    telem.log("br-power", ((DcMotorEx)motor_br.motor).getCurrent(CurrentUnit.MILLIAMPS));
	}
        presentTime = time;
    }

    @Override
    public void periodic() {
        tangentialVelocity = follower.tangentialVelocity();
        double previousVelocity = currentVelocity;
        double dt = presentTime - previousTime;
        if((dt) != 0 && previousPosition != null){
            averagedt = (previousdt+dt)/2;
            velocityX = (currentPosition.x()-previousPosition.x())/(averagedt);
            velocityY = (currentPosition.y()-previousPosition.y())/(averagedt);
            currentVelocity = Math.pow((velocityY*velocityY+velocityX*velocityX),0.5);
            dv = currentVelocity -previousVelocity;
            acceleration = dv/averagedt;
        }
        headingLock.kP = HEADING_P;
        headingLock.kD = HEADING_D;
        if (!driverTurn){
	    turn = 0;
        }
        DrivePowers powers = ManualDrive.fieldCentric(
						      forward,
						      -strafe,
						      -turn,
						      follower.pose().heading()
						      );
        if (driverTurn){
	    // fixme uhhh, what is the toRadians() call doing here?
	    Math.toRadians(targetAngle = follower.pose().heading());
        } else{
            powers = ManualDrive.headingLock(follower, headingLock, powers, targetAngle);
        }
	// currently we're not enabling holding of position since
	// we've seen some weird stuff sometimes (could put this in
	// "panic-mode only" if we wanted)
	if (!isAuto) {
	    // todo needs testing, and then we can enable driveOrHold "if (!isPanic)"
	    if (false) {
		ManualDrive.driveOrHold(follower, powers);
	    } else {
		// basically exactly what "driveOrHold" above does but
		// without the "hold" part
		double inputThreshold = 0.1; // ManualDrive.AUTO_HOLD_INPUT_THRESHOLD;
		boolean inputActive = hasInput(powers, inputThreshold);
		if (inputActive || follower.manual()) {
		    follower.manual(powers);
		}
	    }
	}

        drivebase.setMaxSpeed(turbo ? TURBO_SPEED: MAX_SPEED);
        follower.update();
        //drivebase.driveFieldCentric(strafe, forward, autoTurn, currentPosition.heading(), false);


        previousPosition = currentPosition;
        previousTime = presentTime;
        previousdt = dt;


    }

    // copied from PedroPathing because it's private
    public static boolean hasInput(DrivePowers powers, double threshold) {
        if (powers == null) return false;
        return Math.abs(powers.forward()) > threshold
	    || Math.abs(powers.strafe()) > threshold
	    || Math.abs(powers.turn()) > threshold;
    }
}
