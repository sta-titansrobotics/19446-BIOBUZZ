package biobuzz;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.bosch.BNO055IMU;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.LED;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Orientation;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

import biobuzz.subsystems.CRservoPID;
import biobuzz.subsystems.MotorPID;
import biobuzz.subsystems.VelocityPID;
import biobuzz.tuning;

@Config
@TeleOp
public class coords_auto_duplicate extends OpMode {

    int button2X = 0;
    int button2A = 0;
    int button2B = 0;
    int button2Y = 0;
    int buttonA = 0;
    int buttonB = 0;
    int buttonX = 4;
    int buttonY = 0;

    boolean butAcheck = false;
    boolean butYcheck = false;
    boolean butXcheck = false;
    boolean butBcheck = false;
    boolean but2Acheck = false;
    boolean but2Ycheck = false;
    boolean but2Xcheck = false;
    boolean but2Bcheck = false;

    static double dir;
    static double mag;
    static double pi = Math.PI;

    double rot;

    double offset = 0;
    double oroffset = 0;
    double imureset = 0;
    double sqrt2 = Math.sqrt(2);

    //BNO055IMU imu;
    //Orientation lastAngles = new Orientation();
    //Orientation lastAngles1 = new Orientation();
    double lastAngles;
    double lastAngles1;
    double lastAngles2;
    double angle;
    double angle1;
    double angle2;

    double apriltuner = 0.7;

    List<AprilTagDetection> detections;

    private Limelight3A limelight3A;
    private LLResult llResult;
    private double distance;
    private double avgTx = 0;
    private double avgTy = 0;
    private double avgDistance = 0;
    private int detectedTagCount = 0;

    double hood_start;

    // Define the specific 4 AprilTag IDs to target
    int[] targetTagIds = {30, 31, 32, 33, 34, 35, 36, 37};
    int[] secondtags = {31, 32};
    int[] thirdtags = {30, 33};
    int[] fourthtags = {31, 32};
    int[] fifthtags = {31, 32};

    int id;
    double lastTime = 0;

    boolean patternunlock = false;


    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;

    private DcMotorEx FL;
    private DcMotorEx BL;
    private DcMotorEx FR;
    private DcMotorEx BR;

    private DcMotorEx intake;
    private DcMotorEx rightShoot;
    private DcMotorEx leftShoot;
    private DcMotorEx transfer;

    private CRServo leftExt;
    private CRServo rightExt;
    private CRServo righthood;
    private CRServo lefthood;

    private Servo hoodangle;

    private AnalogInput hoodvolt;

    VelocityPID leftshooterPID;
    VelocityPID rightshooterPID;
    CRservoPID righthoodPID;
    CRservoPID lefthoodPID;

    boolean readyToShoot;
    double shooteravg;
    double hood_position;
    boolean autohood = true;
    boolean prepshoot;

    double targetVelo = 0;
    double lastSpinTarget = -1000;
    double targetHoodPos = 0.35;
    double hoodTrim = 0;
    boolean prevUp = false;
    boolean prevDown = false;
    boolean turretTargetSet = false;
    double turretTargetDeg = 0;

    private GoBildaPinpointDriver pinpoint;

    FtcDashboard dashboard;

    // ---- NEW (duplicate only): SOTM + odometry tracking ----
    // Red HIVE target points (inches, field frame). The nearer one is
    // used for odometry distance/bearing.
    // TeleOp start pose = Case1 park pose (field frame, inches/deg).
    private static final double START_X_INCHES = 13;
    private static final double START_Y_INCHES = 96;
    private static final double START_HEADING_DEG = 0;
    private static final double HIVE1_X = 57.5;
    private static final double HIVE1_Y = 57.5;
    private static final double HIVE2_X = 57.5;
    private static final double HIVE2_Y = 83.5;
    // SOTM constants. Flight time t = FLIGHT_B + FLIGHT_A * d (seconds).
    private static final double SOTM_SIGN = 1.0; // flip to -1 if lead goes the wrong way
    private static final double SOTM_MAX_SPEED = 14.0; // in/s
    private static final double SOTM_MIN_SPEED = 3.0; // in/s
    private static final double SOTM_MAX_LEAD_DEG = 12.0;
    // Dashboard-tunable (Dec 11): flywheel velocity correction per
    // in/s of approach speed. The ball inherits the robot's velocity,
    // so approaching needs less flywheel: target = curve(d) -
    // VEL_PER_INS * vToward. 2.2 = 710 ticks/s / ~320 in/s ball speed
    // (clip 2). Shots long while approaching -> raise; short -> lower.
    public static double VEL_PER_INS = 2.2;
    // Dashboard-tunable: minimum target change (ticks/s) before
    // setTarget() is re-sent while SOTM is on. setTarget() resets
    // PID I/D, so re-sending on every small moving-distance change
    // makes the flywheels hunt/overshoot. Stationary keeps 5.
    public static double SOTM_RESEND_TOL = 15;
    // Flight time measured from Ethan's 30 fps clips (Dec 11):
    // clip 1 (older, slower velocity): 11 frames = 0.367 s at
    // ~50 in. Clip 2 (current velocity): ~3.5 frames = 0.117 s at
    // ~37 in. The two clips use different flywheel velocities, so
    // they cannot share one A/B fit; the constants below anchor to
    // clip 2 (current velocity) with t ~ d / 320 in/s:
    // 0.01 + 0.0029*37.5 = 0.119 s. Provisional until a far
    // (~110-120 in) clip at current velocity fits A from data.
    private static final double FLIGHT_A = 0.0029;
    private static final double FLIGHT_B = 0.01;
    // Odometry turret P-control (same gains/sign as the autos' preset).
    private static final double ODO_TURRET_SIGN = -1.0;
    private static final double ODO_TURRET_KP = 0.02;
    private static final double ODO_TURRET_MAX_POWER = 0.7;
    private static final double ODO_TURRET_TOL_DEG = 3.0;

    boolean sotmEnabled = false;
    boolean prevX2 = false;
    double sotmDistance = 0;
    double sotmOffsetDeg = 0;
    double sotmAimErrorDeg = 0;
    double robotSpeedInPerSec = 0;
    double vTowardField = 0; // in/s toward the HIVE (negative = retreating)
    double flightTimeSec = 0;
    boolean sotmReady = false;

    double robotX = 0;
    double robotY = 0;
    double robotHeadingDeg = 0;
    double odoDistance = 0;
    double odoBearingDeg = 0;
    double shootDistance = 0;
    boolean usingOdoDistance = false;

    @Override
    public void init() {
        // ----------------------Set Up------------------------------------------------
        // Moving
        FL = hardwareMap.get(DcMotorEx.class, "FL");
        BL = hardwareMap.get(DcMotorEx.class, "BL");
        FR = hardwareMap.get(DcMotorEx.class, "FR");
        BR = hardwareMap.get(DcMotorEx.class, "BR");

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        rightShoot = hardwareMap.get(DcMotorEx.class, "rightshoot");
        leftShoot = hardwareMap.get(DcMotorEx.class, "leftshoot");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");

        hoodangle = hardwareMap.get(Servo.class, "hoodangle");

        leftExt = hardwareMap.get(CRServo.class, "intake1");
        rightExt = hardwareMap.get(CRServo.class, "intake2");
        lefthood = hardwareMap.get(CRServo.class, "lefthood");
        righthood = hardwareMap.get(CRServo.class, "righthood");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        // Match Pedro Constants.localizerConfig exactly, so this raw
        // Pinpoint pose is the same robot-center pose the autos use.
        // Without setOffsets, getPosition() reports the pod tracking
        // point instead — up to ~8.9 in from center, rotating with
        // heading, which corrupts odometry distance/bearing.
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setOffsets(6.3920551209937875, -6.124514482152744,
                DistanceUnit.INCH);
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        // Start-pose frame: assume the robot sits at Case1's park pose
        // (13, 96, 0) when TeleOp inits. This puts the Pinpoint pose
        // in the same 0-144 field frame the autos use, so odometry
        // distance/bearing to the HIVE points are meaningful. Only
        // valid when the robot really is at that pose at init (Case1
        // park, or placed there in practice).
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH,
                START_X_INCHES, START_Y_INCHES,
                AngleUnit.DEGREES, START_HEADING_DEG));

        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
        limelight3A.start();

        hoodvolt = hardwareMap.get(AnalogInput.class, "encoder");
        lastAngles2 = hoodvolt.getVoltage() / 3.3 * 360;
        angle2 = lastAngles2;
        hood_start = angle2;

        BR.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        FL.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        BL.setDirection(DcMotorEx.Direction.REVERSE);
        FL.setDirection(DcMotorEx.Direction.REVERSE);

        intake.setDirection(DcMotorEx.Direction.REVERSE);

        rightExt.setDirection(DcMotorEx.Direction.REVERSE);
        lefthood.setDirection(DcMotorEx.Direction.REVERSE);

        leftshooterPID = new VelocityPID(hardwareMap, "leftshoot", DcMotorEx.Direction.FORWARD, tuning.shootkp, tuning.shootki, tuning.shootkd, tuning.shootkf, tuning.shootmax, tuning.shootmin, tuning.voltagecomp);
        rightshooterPID = new VelocityPID(hardwareMap, "rightshoot", DcMotorEx.Direction.REVERSE, tuning.shootkp, tuning.shootki, tuning.shootkd, tuning.shootkf, tuning.shootmax, tuning.shootmin, tuning.voltagecomp);

        lefthoodPID = new CRservoPID(hardwareMap, "lefthood", DcMotorEx.Direction.FORWARD, tuning.hoodkp, tuning.hoodki, tuning.hoodkd);
        righthoodPID = new CRservoPID(hardwareMap, "righthood", DcMotorEx.Direction.FORWARD, tuning.hoodkp, tuning.hoodki, tuning.hoodkd);


        //initAprilTag();
        dashboard = FtcDashboard.getInstance();
        FtcDashboard.getInstance().startCameraStream(limelight3A, 0);

        hoodangle.scaleRange(0, 0.7);
        hoodangle.setPosition(clamp(targetHoodPos / 0.7, 0, 1));
    }

    @Override
    public void loop() {

        pinpoint.update();
        updateLimelight();
        Pose2D pose = pinpoint.getPosition();
        updateOdometry(pose);
        updateSotm();

        shooteravg = (leftshooterPID.velocity()+rightshooterPID.velocity())/2;
        hood_position = hoodangle()+160;

        boolean tagsVisible = detectedTagCount > 0 && avgDistance > 0;

        // Distance source: Limelight when tags are visible, odometry
        // (Pinpoint pose to nearest red HIVE point) when blocked/lost.
        // With SOTM on and tags visible, the virtual (drift-shifted)
        // distance drives velocity/hood instead.
        usingOdoDistance = !tagsVisible;
        if (tagsVisible) {
            shootDistance = sotmEnabled ? sotmDistance : avgDistance;
        } else {
            shootDistance = odoDistance;
        }

        // Velocity: curve on the real distance, then subtract the
        // approach-speed correction when SOTM is on. (The virtual
        // sotmDistance still drives the aim lead; routing velocity
        // through it under-corrected by ~30 ticks/s at 14 in/s
        // approach, because the curve slope is only 0.25/inch.)
        double baseVelo = shootDistance > 0
                ? getVelocityFromDistance(tagsVisible ? avgDistance : shootDistance)
                : tuning.targetvelo;
        targetVelo = (sotmEnabled && tagsVisible)
                ? baseVelo - VEL_PER_INS * vTowardField
                : baseVelo;
        double spinTarget = gamepad2.a ? targetVelo : 0;
        double resendTol = sotmEnabled ? SOTM_RESEND_TOL : 5;
        if (Math.abs(spinTarget - lastSpinTarget) > resendTol) {
            leftshooterPID.setTarget(spinTarget);
            rightshooterPID.setTarget(spinTarget);
            lastSpinTarget = spinTarget;
        }
        readyToShoot = gamepad2.a && Math.abs(targetVelo - shooteravg) < 50
                && (!sotmEnabled || sotmReady);

        boolean up = gamepad2.dpad_up;
        if (up && !prevUp) hoodTrim = clamp(hoodTrim + 0.02, -0.15, 0.15);
        prevUp = up;
        boolean down = gamepad2.dpad_down;
        if (down && !prevDown) hoodTrim = clamp(hoodTrim - 0.02, -0.15, 0.15);
        prevDown = down;

        // SOTM toggle: gamepad2 X (edge-triggered). Off by default.
        boolean x2 = gamepad2.x;
        if (x2 && !prevX2) sotmEnabled = !sotmEnabled;
        prevX2 = x2;

        if (shootDistance > 0) {
            targetHoodPos = clamp(getHoodPosFromDistance(shootDistance) + hoodTrim, 0, 0.7);
        }
        hoodangle.setPosition(targetHoodPos);

        if (gamepad2.right_trigger>0.1) {
            if (readyToShoot){
                intake.setPower(gamepad2.right_trigger);
                transfer.setPower(gamepad2.right_trigger);
            } else {
                intake.setPower(gamepad2.right_trigger);
                transfer.setPower(-0.5);
            }
        } else if (gamepad2.left_trigger>0.1){
            intake.setPower(gamepad2.left_trigger);
            transfer.setPower(-0.5);
        } else if (gamepad2.y){
            intake.setPower(-1);
            transfer.setPower(-1);
        } else {
            intake.setPower(0);
            transfer.setPower(0);
        }

        if (gamepad2.right_bumper){
            leftExt.setPower(1);
            rightExt.setPower(1);
        } else if (gamepad2.left_bumper){
            leftExt.setPower(-1);
            rightExt.setPower(-1);
        } else {
            leftExt.setPower(0);
            rightExt.setPower(0);
        }

        // Turret control priority:
        // 1) Tags visible — Limelight lock (with SOTM lead when enabled).
        // 2) No tags — odometry aim at the nearest red HIVE point.
        // Manual left stick overrides odometry aim whenever it is moved.
        // (The y = 70 180-degree flip was removed Dec 11 — the driver
        // controls turret flips manually.)
        boolean manualTurret = Math.abs(gamepad2.left_stick_x) > 0.08;
        if (autohood) {
            if (tagsVisible) {
                telemetry.addLine("~~~~~~~~~~~~~~~~~~detecting (" + detectedTagCount + " tags)~~~~~~~~~~~~~~~~~~~~~");
                telemetry.addData("Avg TX", avgTx);
                telemetry.addData("power", lefthood.getPower());
                double aimTx = sotmEnabled ? avgTx + sotmOffsetDeg : avgTx;
                lefthoodPID.update(aimTx);
                righthoodPID.update(aimTx);
            } else if (manualTurret) {
                lefthoodPID.stop();
                righthoodPID.stop();
                double stickPower = gamepad2.b ? gamepad2.left_stick_x / 2 : gamepad2.left_stick_x;
                lefthood.setPower(stickPower);
                righthood.setPower(stickPower);
            } else {
                telemetry.addLine("!!! NO TAGS - ODOMETRY AIM !!!");
                lefthoodPID.stop();
                righthoodPID.stop();
                double desiredRel = wrapDeg(odoBearingDeg - robotHeadingDeg);
                double err = wrapDeg(desiredRel - turretRelDeg());
                double power = Math.abs(err) < ODO_TURRET_TOL_DEG ? 0
                        : clamp(ODO_TURRET_SIGN * ODO_TURRET_KP * err,
                        -ODO_TURRET_MAX_POWER, ODO_TURRET_MAX_POWER);
                lefthood.setPower(power);
                righthood.setPower(power);
            }
        } else {
            lefthoodPID.stop();
            righthoodPID.stop();
            lefthood.setPower(gamepad2.left_stick_x);
            righthood.setPower(gamepad2.left_stick_x);
        }



        // ------------------DRIVE TRAIN---------------------------------
        //will cause the offset to be set back to 0

        if (gamepad1.right_bumper && gamepad1.left_bumper){
            offset = fieldangle();
        }

        offset = (fieldangle() - imureset)+tuning.startrotoffset;
        //oroffset = (getAngle()%360) - imureset;

        //imu increases when turning left and decreases when turning right

        //the offset variable tells it how much it has deviated from the original orientation so that it can still move in the correct direction when rotated

        //the dir variable is the variable that determines where we want to be on the sine wave

        if (gamepad1.left_trigger>0.8&&gamepad1.right_trigger>0.8)
            imureset = fieldangle();

        rot = gamepad1.right_stick_x;

        dir = Math.atan2(-gamepad1.left_stick_y, gamepad1.left_stick_x) - offset;
        mag = Math.sqrt(Math.pow(gamepad1.left_stick_x, 2) + Math.pow(gamepad1.left_stick_y, 2));
        mag *= sqrt2;
        if (mag > sqrt2)
            mag = sqrt2;


        //CHANGE ROTATION TO BE CONTROLLED BY GAMEPAD 2
        if (gamepad1.right_trigger>0.1) {
            rot *= 0.5;
            mag *= 0.5;
        }


        if (gamepad1.left_stick_y != 0 || gamepad1.right_stick_x != 0 || gamepad1.left_stick_x != 0 || rot != 0) {
            FR.setPower((Math.sin(dir - (pi / 4)) * mag) - rot);
            FL.setPower((Math.sin(dir + (pi / 4)) * mag) + rot);
            BR.setPower((Math.sin(dir + (pi / 4)) * mag) - rot);
            BL.setPower((Math.sin(dir - (pi / 4)) * mag) + rot);
        } else {
            FL.setPower(0);
            BL.setPower(0);
            FR.setPower(0);
            BR.setPower(0);
        }

        telemetry.addLine("Drivetrain");
        telemetry.addLine("");
        telemetry.addData("FR Power", FR.getPower());
        telemetry.addData("FL Power", FL.getPower());
        telemetry.addData("BR Power", BR.getPower());
        telemetry.addData("BL Power", BL.getPower());


        telemetry.addData("right flywheel spin", rightshooterPID.velocity());
        telemetry.addData("left flywheel spin", leftshooterPID.velocity());
        telemetry.addData("Avg Distance", avgDistance);
        telemetry.addData("Target Velo", targetVelo);
        telemetry.addData("Hood servo pos", targetHoodPos);
        telemetry.addData("Ready to shoot", readyToShoot);


        telemetry.addData("intake power", intake.getPower());
        telemetry.addData("transfer power", transfer.getPower());
        telemetry.addData("intake velocity", intake.getVelocity());
        telemetry.addData("transfer velocity", transfer.getVelocity());
        telemetry.addData("robot angle", fieldangle());

        telemetry.addLine("SOTM + Odometry (duplicate)");
        telemetry.addData("SOTM enabled", sotmEnabled);
        telemetry.addData("Robot X (in)", robotX);
        telemetry.addData("Robot Y (in)", robotY);
        telemetry.addData("Odo distance", odoDistance);
        telemetry.addData("Shoot distance", shootDistance);
        telemetry.addData("Using odo distance", usingOdoDistance);
        telemetry.addData("Robot speed (in/s)", robotSpeedInPerSec);
        telemetry.addData("SOTM offset deg", sotmOffsetDeg);
        telemetry.addData("SOTM aim error", sotmAimErrorDeg);
        telemetry.addData("SOTM ready", sotmReady);
        telemetry.addData("vToward (in/s)", vTowardField);
        telemetry.addData("VEL_PER_INS", VEL_PER_INS);


        telemetry.addLine("");
        telemetry.addLine("<------------------->");
        telemetry.addLine("");

        telemetry.addData("encoder", hood_position);



        //telemetry.addData("", );

        //-----------------apriltagsssssssss------------------------------------

        dashboard.getTelemetry().update();
        //updateLimelight();
        leftshooterPID.update();
        rightshooterPID.update();
        telemetry.update();
    }

    /** This method is called continuously after Init while waiting for "play". **/
    @Override
    public void init_loop() {
        if (gamepad2.x && !but2Xcheck) {
            button2X += 1;
            but2Xcheck = true;
        }

        if (!gamepad2.x) but2Xcheck = false;

        if (but2Xcheck) {
            if (button2X % 2 == 1) {
                telemetry.addLine("1");
            } else {
                telemetry.addLine("2");
            }
        }
    }

    /** This method is called once at the start of the OpMode.
     * It runs all the setup actions, including building paths and starting the path system **/
    @Override
    public void start() {
        button2X = 0;
        but2Xcheck = false;
    }

    /** We do not use this because everything should automatically disable **/
    @Override
    public void stop() {}

    private double hoodangle() {
        double angles = hoodvolt.getVoltage()/3.3*360;

        double deltaAngle = angles - lastAngles2;

        if (deltaAngle < -180)
            deltaAngle += 360;
        else if (deltaAngle > 180)
            deltaAngle -= 360;

        angle2 += deltaAngle;

        lastAngles2 = angles;

        return angle2;
    }

    /** Turret angle relative to its init position, in degrees. */
    private double turretRelDeg() {
        return hoodangle() - hood_start;
    }

    private double wrapDeg(double a) {
        while (a > 180) a -= 360;
        while (a < -180) a += 360;
        return a;
    }

    /**
     * Pinpoint odometry: robot pose in inches, distance and bearing
     * to the nearer red HIVE point.
     */
    private void updateOdometry(Pose2D pose) {
        robotX = pose.getX(DistanceUnit.INCH);
        robotY = pose.getY(DistanceUnit.INCH);
        robotHeadingDeg = pose.getHeading(AngleUnit.DEGREES);

        double d1 = Math.hypot(HIVE1_X - robotX, HIVE1_Y - robotY);
        double d2 = Math.hypot(HIVE2_X - robotX, HIVE2_Y - robotY);
        double targetX = d1 <= d2 ? HIVE1_X : HIVE2_X;
        double targetY = d1 <= d2 ? HIVE1_Y : HIVE2_Y;
        odoDistance = Math.min(d1, d2);
        odoBearingDeg = Math.toDegrees(Math.atan2(targetY - robotY, targetX - robotX));

    }

    /**
     * Shooting on the move: the ball inherits the robot's velocity, so
     * during its flight time it drifts by velocity * flightTime. Aim
     * and spin for the virtual target shifted opposite the drift.
     * Only active with tags visible; sotmReady gates feeding.
     */
    private void updateSotm() {
        // This driver version has no getVelocity(); getVelX/getVelY take
        // a DistanceUnit and return robot-frame velocity per second
        // (X forward, Y strafe). Rotate into the field frame with the
        // current heading. If the strafe sign test fails, negate vyRobot.
        double vxRobot = pinpoint.getVelX(DistanceUnit.INCH);
        double vyRobot = pinpoint.getVelY(DistanceUnit.INCH);
        double headingRad = Math.toRadians(robotHeadingDeg);
        double vx = vxRobot * Math.cos(headingRad) - vyRobot * Math.sin(headingRad);
        double vy = vxRobot * Math.sin(headingRad) + vyRobot * Math.cos(headingRad);
        robotSpeedInPerSec = Math.hypot(vx, vy);

        boolean tagsVisible = detectedTagCount > 0 && avgDistance > 0;
        if (!tagsVisible) {
            vTowardField = 0;
            sotmDistance = avgDistance;
            sotmOffsetDeg = 0;
            sotmAimErrorDeg = avgTx;
            sotmReady = false;
            return;
        }

        // Line of sight to the target in the field frame.
        double losDeg = robotHeadingDeg + turretRelDeg() + avgTx;
        double losRad = Math.toRadians(losDeg);
        // Split field velocity into toward-target and rightward parts.
        double vToward = vx * Math.cos(losRad) + vy * Math.sin(losRad);
        vTowardField = vToward;
        double vRight = -vx * Math.sin(losRad) + vy * Math.cos(losRad);

        flightTimeSec = FLIGHT_B + FLIGHT_A * avgDistance;
        double forward = avgDistance - vToward * flightTimeSec;
        double right = -vRight * flightTimeSec;
        sotmDistance = Math.hypot(forward, right);
        sotmOffsetDeg = SOTM_SIGN * clamp(Math.toDegrees(Math.atan2(right, forward)),
                -SOTM_MAX_LEAD_DEG, SOTM_MAX_LEAD_DEG);
        if (robotSpeedInPerSec < SOTM_MIN_SPEED) {
            sotmOffsetDeg = 0;
            sotmDistance = avgDistance;
        }
        sotmAimErrorDeg = avgTx + sotmOffsetDeg;
        sotmReady = robotSpeedInPerSec <= SOTM_MAX_SPEED
                && Math.abs(sotmAimErrorDeg) < 3.0
                && sotmDistance >= 24 && sotmDistance <= 132;
    }


    private double getAngle() {
        double angles = pinpoint.getHeading(AngleUnit.RADIANS);

        double deltaAngle = angles - lastAngles;

        if (deltaAngle < -180)
            deltaAngle += 360;
        else if (deltaAngle > 180)
            deltaAngle -= 360;

        angle += deltaAngle;

        lastAngles = angles;


        return angle;
    }


    private double fieldangle() {
        double angles = pinpoint.getHeading(AngleUnit.RADIANS);

        double deltaAngle = angles - lastAngles1;

        angle1 += deltaAngle;

        lastAngles1 = angles;

        return angle1;
    }
    public double clamp(double value, double min, double max) {
        return Math.min(Math.max(value, min), max);
    }




    private void updateLimelight() {
        if (limelight3A == null) return;

        limelight3A.updateRobotOrientation(pinpoint.getHeading(AngleUnit.DEGREES));
        llResult = limelight3A.getLatestResult();

        if (llResult != null && llResult.isValid()) {
            double sumTx = 0;
            double sumTy = 0;
            double sumArea = 0;

            Set<Integer> seenTagIds = new HashSet<>();
            List<com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult> fiducials = llResult.getFiducialResults();

            for (com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult fiducial : fiducials) {
                int tagId = fiducial.getFiducialId();

                // Ensure each target tag ID is only counted once
                if (isTargetTag(tagId) && seenTagIds.add(tagId)) {
                    sumTx += fiducial.getTargetXDegrees(); // X angle offset in degrees
                    sumTy += fiducial.getTargetYDegrees(); // Y angle offset in degrees
                    sumArea += fiducial.getTargetArea();   // Target area
                }
            }

            int count = seenTagIds.size();

            if (count >= 1) {
                detectedTagCount = count;
                avgTx = sumTx / count;
                avgTy = sumTy / count;
                double avgArea = sumArea / count;

                // The Limelight SDK gives us target area as a normalized value (0-1),
                // but our formula needs it as a percentage (0-100).
                avgDistance = getDistanceFromTag(avgArea * 100.0);
                distance = avgDistance;

                telemetry.addData("Unique Tags Detected", count);
                telemetry.addData("Avg TX", avgTx);
                telemetry.addData("Avg TY", avgTy);
                telemetry.addData("Avg Target Area", avgArea);
                telemetry.addData("Avg Distance", avgDistance);
                return;
            }
        }

        // If no valid target tags were detected, reset to 0
        detectedTagCount = 0;
        avgTx = 0;
        avgTy = 0;
        avgDistance = 0;
        distance = 0;
    }

    private boolean isTargetTag(int tagId) {
        for (int id : targetTagIds) {
            if (id == tagId) return true;
        }

        return false;
    }

    public double getDistanceFromTag(double ta){

        return 15.35684 * Math.pow(ta, -1.0311);
    }

    public double getVelocityFromDistance(double d){
        if (d<=50) {
            return 612.919 - 0.138411 * d + 0.04 * d * d;
        } else {
            return (d/4)+695;
        }
        //return 444.64617*Math.pow(d, 0.100664);
    }

    public double getHoodPosFromDistance(double d){

        return clamp(0.304788 + 0.00965501 * d + -0.0000258613 * d * d, 0, 0.7);

        //return clamp(0.284045 * Math.pow(1.00724, d), 0, 0.7); // not sure if this is the new or old one
    }


}
