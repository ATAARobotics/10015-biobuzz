package org.firstinspires.ftc.teamcode;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.ParallelRaceGroup;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.pedro.Constants;
@Configurable
public abstract class Auto extends RobotBaseOp {
    double startingTIme;
    protected void bindDriverControls() {}
    protected void bindOperatorControls() {}
    public boolean isAuto() { return true; }
    private static final PoseFactory p = PoseFactory.degrees();
    static double xOffset = 8.124;
    static double yOffset = 8.649;
    boolean noFarSide = false;
    //boolean pushToPark = false;
    boolean doubleCheck = true;
    //boolean basicNearAuto = false;
    //TODO:startposition
    private static final Pose startUp = p.of(46.5 - yOffset, xOffset, 180);//Starting Pose for side where hive is tipped up p.s. sidelength of a tile on the edge is 23.5inch
    //private final Pose startMeet1 = p.of(19 - xOffset, 39 - yOffset, 0); //starting position up side
    private final Pose startDown = p.of(xOffset, 141 - yOffset, 270); //starting position on down side
    //TODO:flower
  /*
  private final Pose controlPointSharedBetweenShootAndFlower = p.of(52, 85, 270); //control point between shoot position and flower intake
  private final Pose flowerIntakeFar = p.of(47.13, 126, 90); //flower intake down side (across from the hive)
  private final Pose farFlowerPickUp = p.of(46.4,122,90);//Pick up the flower at the far side
  private final Pose pointTowardsFlower = p.of(58,118.1,90); //rotate to point towards flower
  */
    //TODO:garden
    private final Pose gardenIntakeCorner = p.of(xOffset+0.5,yOffset+3,270); //getting into the corner for efficient garden intake
    private final Pose garden = p.of(11.5,12,260);//Pose to prepare to intake garden
    //TODO:shootposition
    private final Pose doubleCheckPartner = p.of(30+xOffset, yOffset + 5.1, 270); //check if the hive has tipped or not
    private final Pose shootUp = p.of(42 + xOffset, yOffset+12, 90); //general shooting position up side
    //private final Pose shootFar = p.of(58,118,270);//Shoot at the far side
    //private final Pose shootOtherBasket = p.of(23.5+xOffset, 141.5 - yOffset - 6, 270); //shoot on the down side
    //private final Pose shootFarControlPoint = p.of(32.1,135.8,270); // control point when driving from garden to far shoot
    private final Pose checkAprilTag = p.of(47.5, 118, 100); //waiting to see april tag (to know if hive has tipped)
    //private final Pose shootFar = p.of(60.96, 125, 270); old coordiantes for shootfar
    private final Pose shootFar = p.of(48.45, 124.26, 270);
    //TODO:park
    private final Pose park = p.of(13.0, 115.3, 270); //park down side TODO: parkMeet1 and parkFar can be the same?
    //private final Pose parkMeet1 = p.of(9.65+8, 117.57, 0); //parking position from down side //TODO: parkMeet1 and parkFar can be the same?
    //private final Pose parkMeet1Close = p.of(9.65+8, 105, 0); //parking position from up side
    //private final Pose endParkSolo = p.of(9.64,115,0); //Parking in zone at end alone
    //private final Pose controlParkFromGarden = p.of(41.09, 57.37, 90); //Control point for option where we don't go to other side
    //private final Pose parkOnEdge = p.of(8.25, 96.59,90); //Park closer to the edge to stay out of partner's way
    private final Pose prepareToBumpPartner = p.of(15.25,64.16,270); //So we don't destroy them
    //private final Pose controlPointToPrepareToBumpPartner = p.of(41.09,57.37,90); //Exactly what it sounds like
    private final Pose bumpPartner = p.of(16, 93.33, 270); //Push partner into park position


    //far auto poses (includes poses for meet 1 and general far auto poses)
    //meet 1 auto poses (includes doublechecking partner)


    class Delay extends CommandBase {
        double seconds;
        double start;
        public Delay(double s) {
            seconds = s;
        }
        public void initialize(){
            start = time;
        }
        public boolean isFinished(){
            return (time - start) > seconds;
        }
    }
    class WaitForTip extends CommandBase {
        TipDetector.TippedSide target;
        public WaitForTip(TipDetector.TippedSide target) {
            this.target = target;
        }
        public boolean isFinished(){
            return tipDetector.tip() == target;
        }
    }

    class WaitForElapsedTime extends CommandBase {
        double timeTarget;

        public WaitForElapsedTime(double target) {
            this.timeTarget = target;
        }
        public boolean isFinished(){
            return (time-startingTIme) >= timeTarget;
        }
    }
    private Path goToNearShoot(){
        return line(startUp, shootUp).linear(startUp, shootUp);
    }
    private Path gardenPickUp() {
        Pose controlGarden = p.of(35.3, 36.9, 90); //Control point on way to pick up garden
        return curve(shootUp, controlGarden, garden).linear(shootUp, garden);
    }
    private Path pushPartner(){
        return line(prepareToBumpPartner, bumpPartner).linear(prepareToBumpPartner, bumpPartner);
    }

    //basic far auto paths
    private Path startToAprilTags(){
        Pose controlPointCheckTag = p.of(28, 122, 90);
        return curve(startDown, controlPointCheckTag, checkAprilTag).linear(startDown, checkAprilTag);
    }
    private Path gardenToDoubleCheck(){
        return line(gardenIntakeCorner, doubleCheckPartner).linear(gardenIntakeCorner, doubleCheckPartner);
    }
    private Path doubleCheckToShootNear(){
        return line(doubleCheckPartner, shootUp).linear(doubleCheckPartner, shootUp);
    }
    private Path doubleChecktoShootFar(){
        return line(doubleCheckPartner, shootFar).linear(doubleCheckPartner, shootFar);
    }
    private Path shootFarToPush(){
        Pose controlPointShootFarToPush = p.of(50, 60.86, 270);
        return curve(shootFar, controlPointShootFarToPush, prepareToBumpPartner).linear(shootFar, prepareToBumpPartner);
    }
    private Path shootNearToPark(){
        Pose controlPointLongPark = p.of(22.32, 23.61, 0);//control point for parking from up side
        return curve(doubleCheckPartner, controlPointLongPark, park).linear(doubleCheckPartner, park);
    }
    private Path gardenIntakePath(){
        return line(garden,gardenIntakeCorner).linear(garden,gardenIntakeCorner);
    }
    private Path shootNearToPreparePush(){
        Pose controlPointShootUpToPush = p.of(29, 52, 90);
        return curve(shootUp, controlPointShootUpToPush,prepareToBumpPartner).linear(shootUp,prepareToBumpPartner);
    }
    private Path pushToPark(){
        return line(prepareToBumpPartner, bumpPartner).linear(prepareToBumpPartner,bumpPartner);
    }
    private Path aprilTagToshootPreloads(){
        return line(checkAprilTag, shootFar).linear(checkAprilTag,shootFar);
    }
    private Path startToDownShoot(){
        return line(startDown, shootFar).linear(startDown, shootFar);
    }
    private Path downShootToPark(){
        Pose parkFar = p.of(16, 123, 0);
        return line(shootFar, parkFar).linear(shootFar, parkFar);
    }
   /*private Path shootPreloadsToPark(){
       return line(shootFar, park).linear(shootFar,park);
   }
    */

    // prototyping a more concise and easier to read + modify method
    // we keep a "static" of the "last pose we did" so we can do "lineTo()" etc
    // ...a bit of magic, but makes it nice


    private static Pose lastPosition = startUp;

    protected Command lineTo(Pose dest, double seconds) {
        Command go = new FollowPathCommand(drive.follower, line(lastPosition, dest).linear(lastPosition, dest));
        lastPosition = dest;
        return go.withTimeout((long)(seconds * 1000)); // this is in milliseconds
    }

    protected Command curveTo(Pose dest, Pose control, double seconds) {
        Command go = new FollowPathCommand(drive.follower, curve(lastPosition, control, dest).linear(lastPosition, dest));
        lastPosition = dest;
        return go.withTimeout((long)(seconds * 1000)); // this is in milliseconds
    }

    private Command upSideAutoMeet2() {
        SequentialCommandGroup auto = new SequentialCommandGroup();
        Pose shoot = p.of(42 + xOffset, yOffset + 6, 90); //general shooting position up side
        auto.addCommands(new InstantCommand(transfer::setCrashBarPollen));
        auto.addCommands(lineTo(shoot, 2.0));
        auto.addCommands(new AutoShoot());
        auto.addCommands(new StartAutoIntake());
        // new we do a "race": if the intake fills up, we abort and go
        // shoot .. otherwise we do all the moves and then go shoot
        // whatever we got
        SequentialCommandGroup intakeGarden = new SequentialCommandGroup();
        Pose preGarden = p.of(xOffset + 3.5, yOffset + 4.0, 260);
        Pose inGarden = p.of(xOffset + 1.0, yOffset+2.0, 270);
        Pose controlGarden = p.of(35.3, 36.9, 90); //Control point on way to pick up garden
        auto.addCommands(curveTo(preGarden, controlGarden, 2.0));

        intakeGarden.addCommands(new Delay(0.5));
        intakeGarden.addCommands(lineTo(inGarden, 2.0));
        intakeGarden.addCommands(new Delay(1.0));

        auto.addCommands(new ParallelRaceGroup(intakeGarden, new WaitForFullIntake()));

        // regardless of who won the race above, stop the intake and go shoot
        Pose checkTip = p.of(35 + xOffset, yOffset + 4.0, 230); //check if the hive has tipped or not
        auto.addCommands(new StopAutoIntake());
        auto.addCommands(new InstantCommand(transfer::setCrashBarNothing));
        auto.addCommands(lineTo(checkTip, 2.0));
        auto.addCommands(new Delay(1.0));
        auto.addCommands(new InstantCommand(transfer::setCrashBarPollen));

        // can have control points "declared" in here like this if we want
        Pose controlPointShootUpToPush = p.of(24, 47, 90);

        Pose downShoot = p.of(23.5+xOffset, 141.5 - yOffset - 15, 270);

        // once at double-check location we decide whether to shoot
        // from here, or drive to other side
        SequentialCommandGroup tipped = new SequentialCommandGroup();
        // if the hive has tipped already, we do this .. which goes to the other side
        tipped.addCommands(
            curveTo(downShoot, p.of(10,24, 270),8.0),
            // should we also wait here??
            //new WaitForTip(TipDetector.TippedSide.SCORING),
            new AutoShoot(),
            new Delay(0.5),
            // ...or we can just put control points "inline" like this too
            curveTo(prepareToBumpPartner, p.of(50, 60.86, 270),  8.0),
            new WaitForElapsedTime(25.0),
            lineTo(bumpPartner, 5.0)
        );

        // TRICKY: reset our static "last position" so the pathing works out properly for these moves!
        lastPosition = doubleCheckPartner;
        SequentialCommandGroup notTipped = new SequentialCommandGroup();
        notTipped.addCommands(
            lineTo(shoot, 2.0),
            new AutoShoot(),
            new Delay(0.5),
            // push to park
            curveTo(prepareToBumpPartner, controlPointShootUpToPush, 8.0),
            new WaitForElapsedTime(25.0),
            lineTo(bumpPartner, 5.0)
        );
        auto.addCommands(
                //fixme: always not tipped when camera unplugged
                new ConditionalCommand(notTipped, notTipped, () -> {return (tipDetector.tip() == TipDetector.TippedSide.SCORING);})
        );
        return auto;
    }




    private Command autoRoutineUp() {
        SequentialCommandGroup auto = new SequentialCommandGroup();
        auto.addCommands(new InstantCommand(transfer::setCrashBarPollen));
        auto.addCommands(new FollowPathCommand(drive.follower, goToNearShoot()).withTimeout(2000));
        auto.addCommands(new AutoShoot());
        auto.addCommands(new StartAutoIntake());
        auto.addCommands(new FollowPathCommand(drive.follower, gardenPickUp()).withTimeout(2000));
        auto.addCommands(new Delay(0.5));
        auto.addCommands(new FollowPathCommand(drive.follower, gardenIntakePath()).withTimeout(2000));
        auto.addCommands(new Delay(1.0));
        auto.addCommands(new StopAutoIntake());
        auto.addCommands(new InstantCommand(transfer::setCrashBarNothing));
        auto.addCommands(new FollowPathCommand(drive.follower, gardenToDoubleCheck()).withTimeout(2000));
        auto.addCommands(new InstantCommand(transfer::setCrashBarPollen));
        // once at double-check location we decide whether to shoot
        // from here, or drive to other side
        SequentialCommandGroup tipped = new SequentialCommandGroup();
        tipped.addCommands(
                new FollowPathCommand(drive.follower, doubleChecktoShootFar()).withTimeout(2000),
                // should we also wait here??
                //new WaitForTip(TipDetector.TippedSide.SCORING),
                new AutoShoot(),
                new Delay(0.5),
                new FollowPathCommand(drive.follower, shootFarToPush()).withTimeout(2000),
                new WaitForElapsedTime(25.0),
                new FollowPathCommand(drive.follower, pushToPark()).withTimeout(2000)
                );
        SequentialCommandGroup notTipped = new SequentialCommandGroup();
        notTipped.addCommands(
                new FollowPathCommand(drive.follower, doubleCheckToShootNear()).withTimeout(2000),
                new AutoShoot(),
                new Delay(0.5),
                new FollowPathCommand(drive.follower, shootNearToPreparePush()).withTimeout(2000),
                new FollowPathCommand(drive.follower, pushPartner()).withTimeout(2000),
                new WaitForElapsedTime(25.0),
                new FollowPathCommand(drive.follower, pushToPark()).withTimeout(5000)
        );
        auto.addCommands(
                new ConditionalCommand(tipped, notTipped, () -> {return (tipDetector.tip() == TipDetector.TippedSide.UNKNOWN);})
        );
        return auto;
    }
    private Command autoRoutineDown(){

        //down auto for meet 1
        SequentialCommandGroup autoDown = new SequentialCommandGroup();
        autoDown.addCommands(new InstantCommand(transfer::setCrashBarPollen).withTimeout(2000));
        autoDown.addCommands(new FollowPathCommand(drive.follower, startToAprilTags()).withTimeout(2000));
        TipDetector.TippedSide target = TipDetector.TippedSide.SCORING;
        if(isRedAlliance()){
            target = TipDetector.TippedSide.SCORING;
        }
        else if(!isRedAlliance()){
            target = TipDetector.TippedSide.AUDIENCE;
        }
        autoDown.addCommands(new WaitForTip(target).withTimeout(20000));
        autoDown.addCommands(new FollowPathCommand(drive.follower, aprilTagToshootPreloads()).withTimeout(2000));
        autoDown.addCommands(new AutoShoot());
        autoDown.addCommands(new FollowPathCommand(drive.follower, shootFarToPush()).withTimeout(2000));
        autoDown.addCommands(new WaitForElapsedTime(25.0));
        autoDown.addCommands(new FollowPathCommand(drive.follower, pushToPark()).withTimeout(2000));
        // autoDown.addCommands(new FollowPathCommand(drive.follower, shootPreloadsToPark()));
        return autoDown;
      /*
      //TODO:Desired outcome for far auto, uses flowers as well
      autoDown.addCommands(new FollowPathCommand(drive.follower, startToAprilTags()));
      autoDown.addCommands(new WaitForTip(TipDetector.TippedSide.SCORING));
      autoDown.addCommands(new FollowPathCommand(drive.follower, aprilTagToShoot()));
      autoDown.addCommands(new FollowPathCommand(drive.follower, shootToFlowerIntake()));
      autoDown.addCommands(new FollowPathCommand(drive.follower, flowerToShoot()));
      autoDown.addCommands(new FollowPathCommand(drive.follower, shootToPark()));
      return autoDown;
       */
    }
    private Command meetTwoDown(){
        SequentialCommandGroup meetTwoDown = new SequentialCommandGroup();
        meetTwoDown.addCommands(new InstantCommand(transfer::setCrashBarPollen).withTimeout(2000));
        meetTwoDown.addCommands(new Delay(23));
        meetTwoDown.addCommands(new FollowPathCommand(drive.follower, startToDownShoot()).withTimeout(2000));
        meetTwoDown.addCommands(new AutoShoot());
        meetTwoDown.addCommands(new FollowPathCommand(drive.follower, downShootToPark()).withTimeout(2000));
        return meetTwoDown;
    }
    private final Pose testStart = p.of(73-xOffset, yOffset, 90);
    private final Pose testEnd = p.of(73-xOffset, 120, 90);
    private Path testPath(){
        return line(testStart, testEnd).linear(testStart, testEnd);
    }
    private Command test(){
        SequentialCommandGroup testAuto = new SequentialCommandGroup();
        testAuto.addCommands(new FollowPathCommand(drive.follower, testPath()).withTimeout(2000));
        return testAuto;
    }
    @Override
    public void init() {
        super.init();
        //Scheduler.reset();
        drive.follower = Constants.create(hardwareMap);
        if (getStartZone() == StartZone.UP){
            drive.follower.setPose(startUp);
        }
        else if(getStartZone() == StartZone.DOWN){
            drive.follower.setPose(startDown);
        }
        //drive.follower.setPose(testStart);
    }
    @Override
    public void init_loop() {
        super.init_loop();
        readControls();
        //Stay on the near side during auto
        if (operator.wasJustPressed(GamepadKeys.Button.DPAD_UP)) {
            noFarSide = true;
        } else if(operator.wasJustPressed(GamepadKeys.Button.B)){
            noFarSide = false;
        }// figure out how to make it toggle!
        //Bump the partner into the parking zone, then continue default path
 /*     if (operator.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) {
          pushToPark = true;
      } else if(operator.wasJustPressed(GamepadKeys.Button.A)){
          pushToPark = false;
      }
  */
        if (operator.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)){
            doubleCheck = true;
        }
        if (operator.wasJustPressed(GamepadKeys.Button.Y)){
            doubleCheck = false;
        }
        //  telemetry.addData("Don't shoot on the other side (when upside) \n Dpad up to turn on, b to turn off", noFarSide);
        // telemetry.addData("Push partner. DPAD DOWN to enable, A to disable", pushToPark);
        //   telemetry.addData("Meet 1 with partner. DPAD LEFT to enable, Y to disable.", doubleCheck);
        telemetry.addData("time: ", time);
        telemetry.update();
    }
    @Override
    public void start() {
        startingTIme = time;
        super.start();
        OpmodeStorage.autoRan=true;
        if(getStartZone() == StartZone.UP){
            //CommandScheduler.getInstance().schedule(autoRoutineUp());
            CommandScheduler.getInstance().schedule(upSideAutoMeet2());
        }
        else if(getStartZone() == StartZone.DOWN){
            CommandScheduler.getInstance().schedule(meetTwoDown());
        }
        //  CommandScheduler.getInstance().schedule(test());
    }
    @Override
    public void loop() {
        super.loop();
        drive.follower.update();
    }
    @Override
    public void stop(){
        OpmodeStorage.autonomousEndPose = drive.follower.pose(); //saves your position in that file
    }
}
