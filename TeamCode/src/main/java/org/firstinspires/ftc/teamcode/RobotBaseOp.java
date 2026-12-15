package org.firstinspires.ftc.teamcode;

// import android.graphics.Color;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.util.Timing;
import java.util.concurrent.TimeUnit;

import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
//import org.firstinspires.ftc.vision.opencv.Circle;
//import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
//import org.firstinspires.ftc.vision.opencv.ColorRange;
//import org.firstinspires.ftc.vision.opencv.ColorSpace;
//import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import org.firstinspires.ftc.teamcode.vision.PollenDetector;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

//import org.opencv.core.Scalar;

import java.util.List;


@Configurable
public abstract class RobotBaseOp extends OpMode {
    public static boolean MEASURE_AMPS = false;

    double xOffset = 8.124;
    double yOffset = 8.649;
    public static double TARGET_X = 58.2;
    public static double TARGET_Y_UPSIDE = 51.5;//dec 7
    public static double TARGET_Y_DOWNSIDE;
    double ROBOT_CENTER_TO_TURRET = 6.07;
    public double turretX;
    public double turretY;
    boolean turretAutoAim = true;
    double geometricTargetHeading;
    HyperTelemetry telem;
    GamepadEx driver;
    GamepadEx operator;

    VoltageSensor battery;
    List<LynxModule> allHubs;

    int loops;
    Timing.Stopwatch runtime;

    Drive drive;
    Transfer transfer;
    Shooter shooter;
    Turret turret;
    double frameCenter;

    PollenDetector pollenDetector;
    VisionPortal portal;

    private IMU hubImu;

    public enum StartZone {UP, DOWN}
    public enum Alliance {RED, BLUE}
    public abstract Alliance getAlliance();
    public enum ShootState{WAIT_SHOOT, SPIN_UP, SHOOT, REJECT, DONE}
    public AutoShoot shooting = null;
    public static double POLLEN_P = 0.0013;
    public static double POLLEN_I = 0;
    public static double POLLEN_D = 0.0001;
    public static double SHOOT_FEED_SECONDS = 2.4;
    public static double REJECT_SECONDS = 0.30;
    private final PIDController pollenTurnPID = new PIDController(POLLEN_P, POLLEN_I, POLLEN_D);
    Servo indicatorLight;
    public static double GREEN = 0.5;

    AprilTagProcessor tags;
    TipDetector tipDetector;
    Alliance alliance;
    // we don't actually "know" in teleop, and also shouldn't care, so
    // we provide a default implementation
    public StartZone getStartZone() {
        return StartZone.UP;
    }

    // the "panic" red + blue tele op modes return true here
    public boolean isPanic() { return false; }

    public abstract boolean isAuto();

    protected abstract void bindOperatorControls();
    protected abstract void bindDriverControls();

    public boolean isRedAlliance() {
        return getAlliance() == Alliance.RED;
    }

    @Override
    public void init() {

        telem =  new HyperTelemetry(telemetry);
        driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);



        drive = new Drive(hardwareMap, isRedAlliance(), isAuto(), isPanic(), telem);
        if (isAuto()){
            tags = new AprilTagProcessor.Builder().build();
            portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(tags)
                .build();
        } else{
            tags = null;
        }
        tipDetector = new TipDetector(tags, telem, getAlliance(),drive);
        shooter = new Shooter(hardwareMap, telem, battery);
        transfer = new Transfer(hardwareMap, telem);
        turret = new Turret(hardwareMap, telem, drive, isAuto());

        hubImu = hardwareMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot hubMount = new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        );
        hubImu.initialize(new IMU.Parameters(hubMount));

//
        indicatorLight = hardwareMap.get(Servo.class, "indicator");//port 2 expansion
        battery = hardwareMap.voltageSensor.get("Control Hub");

        // (Do not remove this, we absolutely have problems without cancelling this)
        // Cancel all previous commands
        CommandScheduler.getInstance().reset();

        CommandScheduler.getInstance().registerSubsystem(drive);
        CommandScheduler.getInstance().registerSubsystem(transfer);
        CommandScheduler.getInstance().registerSubsystem(tipDetector);
        CommandScheduler.getInstance().registerSubsystem(shooter);
        CommandScheduler.getInstance().registerSubsystem(turret);

        // set up controls
        bindOperatorControls();
        bindDriverControls();

        // set up for bulk-reads of encoders etc (in MANUAL we *must*
        // remember to clear the cache once per cycle or we'll always
        // have stale values)
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        loops = 0;
        runtime = new Timing.Stopwatch(TimeUnit.MILLISECONDS);

        // camera and vision setup


        /*pollenDetector = new PollenDetector();


          portal = new VisionPortal.Builder()
          .addProcessor(pollenDetector)
          .setCameraResolution(new Size(640, 480))
          .setCamera(
          hardwareMap.get(
          WebcamName.class,
          "Webcam 1"))
          .build();*/

        telemetry.setMsTransmissionInterval(250);   // Speed up telemetry updates for debugging.
        //transmission interval is usual set to 20, but we believe this is a cause to our dc issues.
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);
    }


    protected void readSensors() {
        turret.readSensors(time);
        drive.readSensors(time);
        transfer.readSensors(time);
    }

    protected void readControls() {
        driver.readButtons();
        operator.readButtons();
    }

    protected void clearCache() {
        // make sure we get fresh values for all encoders
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
    }

    protected void logTelemetry() {
        telem.log("elapsed", runtime.elapsedTime());
        telem.log("time", time);
        telem.log("battery", battery.getVoltage());
        telem.log("alliance", getAlliance());
        telem.logBoth("X", drive.currentPosition.x());
        telem.logBoth("Y", drive.currentPosition.y());
        telem.logBoth("heading", Math.toDegrees(drive.currentPosition.heading()));
        telem.logBoth("Operator rpm tweak", shooter.operatorTweak);
        telem.logBoth("Operator turret tweak", turret.operatorOffset);
        telem.logBoth("Auto Aim", turretAutoAim);
        telem.logBoth("Camera enabled", tags != null);
        telem.log("velocity",drive.getVelocity());
        telem.log("acceleration",drive.acceleration);
        telem.log("velocity-x", drive.velocityX);
        telem.log("velocity-y", drive.velocityY);
        double seconds = runtime.elapsedTime() / 1000.0;
        double fps = loops / seconds;
        telem.logBoth("fps", fps);
        telem.logBoth("tangentialVelocity",drive.tangentialVelocity);
    }

    @Override
    public void start() {
        // This is right above the loading zone for blue, touching the wall. Red is below the loading zone. Both face the hive.
        //drive.setPosition(new Pose2D(DistanceUnit.INCH, isRedAlliance() ? drive.blueXToRedX(141 - yOffset): 141 - yOffset,
        //  isRedAlliance() ? drive.blueYToRedY(47 + xOffset):47 + xOffset,
        // AngleUnit.DEGREES, isRedAlliance() ? drive.blueHeadingToRedHeading(180) :180));

        if(OpmodeStorage.autoRan==true){
            if( !isPanic()){
                drive.follower.setPose(OpmodeStorage.autonomousEndPose);
            }
        }
        else{
            if (!isAuto() &&  !isPanic()) {
                drive.follower.setPose(new Pose( 47.5 - yOffset, xOffset, Math.toRadians(180)));
            }
        }
        if (isPanic()) {

            drive.follower.setPose(new Pose(0, 0, Math.toRadians(90)));
        }
        drive.follower.update();
        loops = 0;
       // runtime.reset();
        runtime.start();
        turret.start();
        //  shooter.start();
    }

    @Override
    public void init_loop() {
        clearCache();
    }

    public class StartAutoIntake extends CommandBase{
        public StartAutoIntake(){
            addRequirements(transfer);
        }
        @Override
        public void execute() {
            // todo: move to method in Transfer
            transfer.setCrashBarPollen();
            transfer.pollenBlocked();
            transfer.runIntake();
            transfer.runTransfer();
        }
        @Override
        public boolean isFinished(){

            return true; // Until cancelled; later check if magazine is full
        }

        @Override
        public void end(boolean interrupted) {
        }
    }
    public class StopAutoIntake extends CommandBase{
        public StopAutoIntake(){
            addRequirements(transfer);
        }
        @Override
        public void execute(){
            // todo: move to method in Transfer
            transfer.stopIntake();
            transfer.stopTransfer();
            transfer.pollenBlocked();
        }
        @Override
        public boolean isFinished(){
            return true;
        }
    }
    public class WaitForFullIntake extends CommandBase{
        public WaitForFullIntake(){
            addRequirements(transfer);
        }
        @Override
        public boolean isFinished(){
            return transfer.isMagazineFull();
        }
    }

    public class AutoShoot extends CommandBase{
        private ShootState state;
        private final ElapsedTime feedTimer = new ElapsedTime();
        private final ElapsedTime rejectTimer = new ElapsedTime();
        private final ElapsedTime shootTimer = new ElapsedTime();
       
        public AutoShoot() {
            addRequirements(shooter);
            addRequirements(transfer);
            addRequirements(turret);
        }
        @Override
        public void initialize(){
            shootTimer.reset();
            state = ShootState.WAIT_SHOOT;
            transfer.idle();
            shooter.setRpm();
            if (turretAutoAim || isAuto()) {
                turret.faceFieldAngle(geometricTargetHeading);
            }
        }
        @Override
        public void execute() {
            if (turretAutoAim) {
                turret.faceFieldAngle(geometricTargetHeading);
            }
            switch (state) {
            case WAIT_SHOOT:
                if (readyToShoot() || driver.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)|| shootTimer.seconds() > 1.5) {
                    transfer.shoot();
                    feedTimer.reset();
                    state = ShootState.SHOOT;
                }
                break;

            case SHOOT:
                if (feedTimer.seconds() >= SHOOT_FEED_SECONDS) {
                    state = ShootState.REJECT;
                    transfer.reverseTransfer();
                    rejectTimer.reset();
                }
                break;

            case REJECT:
                if (rejectTimer.seconds() >= REJECT_SECONDS) {
                    state = ShootState.DONE;
                    stopEverything();
                }
                break;

            case DONE:
                break;
            }
        }
        public void userCancel(){
            state = ShootState.DONE;
            stopEverything();
        }

        @Override
        public boolean isFinished(){
            return state == ShootState.DONE;
        }
        public void stopEverything(){
            shooter.stopRpm();
            if (turretAutoAim) {
                turret.faceRobotAngle(90.0);
            }
            transfer.idle();
        }

        @Override
        public void end(boolean interrupted) {
            stopEverything();
        }
    }
    public class TeleShoot extends CommandBase{
        private ShootState state;
        private final ElapsedTime feedTimer = new ElapsedTime();
        private final ElapsedTime rejectTimer = new ElapsedTime();
        private final ElapsedTime shootTimer = new ElapsedTime();
        public TeleShoot() {
            addRequirements(shooter);
            addRequirements(transfer);
            addRequirements(turret);
        }
        @Override
        public void initialize(){
            state = ShootState.SPIN_UP;
            shootTimer.reset();
            transfer.idle();
            shooter.setRpm();
            if (turretAutoAim) {
                turret.faceFieldAngle(geometricTargetHeading);
            }
        }
        @Override
        public void execute() {
            if (turretAutoAim) {
                turret.faceFieldAngle(geometricTargetHeading);
            }
            switch (state) {
                case SPIN_UP:
                    if (driver.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
                        state = ShootState.WAIT_SHOOT;
                    }
                    break;

                case WAIT_SHOOT:
                    if (readyToShoot() || driver.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
                        transfer.shoot();
                        state = ShootState.SHOOT;
                        feedTimer.reset();
                    }
                    break;

                case SHOOT:
                    if (feedTimer.seconds() >= SHOOT_FEED_SECONDS) {
                        state = ShootState.REJECT;
                        transfer.reverseTransfer();
                        rejectTimer.reset();
                    }
                    break;

                case REJECT:
                    if (rejectTimer.seconds() >= REJECT_SECONDS) {
                        state = ShootState.DONE;
                        stopEverything();
                    }
                    break;

                case DONE:
                    break;
            }
        }
        @Override
        public boolean isFinished(){
            return state == ShootState.DONE;
        }
        public void stopEverything(){
            shooter.stopRpm();
            if (turretAutoAim) {
                turret.faceRobotAngle(90.0);
            }
            transfer.idle();
        }

        @Override
        public void end(boolean interrupted) {
            stopEverything();
        }
    }
    public void toggleAutoAim(){
        if (turretAutoAim){
            turretAutoAim = false;
        }
        else{
            turretAutoAim = true;
        }
    }

    public boolean readyToShoot(){
        return shooter.isAtSpeed() && turret.isReady();
    }

    public class TriggerHeld extends Trigger {
        GamepadEx pad;
        GamepadKeys.Trigger trigger;

        public TriggerHeld(GamepadEx gp, GamepadKeys.Trigger tr) {
            pad = gp;
            trigger = tr;
        }

        @Override
        public boolean get() {
            return (pad.getTrigger(trigger) > 0.5);
        }
    }

    @Override
    public void loop() {
        if(isPanic()){
            telem.logDrivers("PANIC", "MODE");
        }
        /*if (drive.getPosition().getY(DistanceUnit.INCH) > 70.75){
            turret.operatorOffset = -turret.operatorOffset;
        } else{

        }*/

        loops++;
        clearCache();
        readControls();
        readSensors();

        double robotHeading = drive.getPosition().heading();
        double robotX = drive.getPosition().x();
        double robotY = drive.getPosition().y();

        double targetY;
        TARGET_Y_DOWNSIDE = 141.5 - TARGET_Y_UPSIDE;
        if (drive.getPosition().y() > 70.75){
            targetY = TARGET_Y_DOWNSIDE;
        } else{
            targetY = TARGET_Y_UPSIDE;
        }

        if (turretAutoAim) {
            turretX = robotX - (ROBOT_CENTER_TO_TURRET * Math.cos(robotHeading));
            turretY = robotY - (ROBOT_CENTER_TO_TURRET * Math.sin(robotHeading));
            telem.log("turret-x", turretX);
            telem.log("turret-y", turretY);
            telem.log("panic-mode", isPanic());

            geometricTargetHeading = Math.toDegrees(Math.atan2(targetY - turretY, TARGET_X - turretX));
            if (geometricTargetHeading < 0.0){
                geometricTargetHeading += 360;
            }
            telem.log("turret-raw-target", geometricTargetHeading);
            if (!isAuto()) {
            //    turret.faceFieldAngle(geometricTargetHeading);
            }
        }

        double distanceFromTargetX = TARGET_X - turretX;
        double distanceFromTargetY = targetY - turretY;
        double distanceFromTarget = Math.sqrt(Math.pow(distanceFromTargetX, 2) + Math.pow(distanceFromTargetY, 2));
        telem.logBoth("distance-from-target", distanceFromTarget);

        double hubYaw = hubImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        hubYaw += 180;

        telem.log("rev-hub-yaw-deg", hubYaw);
        // let the command scheduler do stuff
        CommandScheduler.getInstance().run();

        // subsystems can log things (.update() must run after
        // CommandScheduler::run so that anything logged in subsystems
        // is emitted)
        logTelemetry();
        telem.update();
    }

    @Override
    public void stop() {
        drive.stop();

        if (portal != null) {
            portal.close();
            portal = null;
        }
        // Cancel all previous commands
        CommandScheduler.getInstance().reset();
    }
}
