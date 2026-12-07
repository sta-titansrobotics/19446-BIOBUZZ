package biobuzz;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

import biobuzz.subsystems.VelocityPID;
import biobuzz.tuning;

/**
 * Standalone bench-tuning OpMode (no ShooterCurves dependency).
 * Chain: Limelight ta -> distance -> flywheel velocity + hood servo position.
 *
 * Hood control is in SERVO POSITION, not degrees: 0.0 = hood straight,
 * 0.7 = max bend (the measured travel range). No degree calibration needed —
 * the curve fits position directly.
 *
 * Tune in this order (tape measure = ground truth):
 *   1. Distance: record (Avg Area %, taped distance) -> Desmos power fit
 *      y1 ~ a*x1^b -> DIST_K=a, DIST_EXP=b.
 *   2. Velocity: at each taped distance, find the flywheel speed that lands balls
 *      in the CELL -> Desmos quadratic y1 ~ a*x1^2 + b*x1 + c
 *      -> VEL_C=a, VEL_B=b, VEL_A=c.
 *   3. Hood: at each distance (velocity on the curve), step the servo position
 *      until the group centers -> Desmos quadratic -> HOOD_POS_C=a, HOOD_POS_B=b, HOOD_POS_A=c.
 * Coefficients tuned here are local to this file — copy the final values into
 * ShooterCurves when done. Dashboard edits reset on app restart, so write
 * finals into the code.
 *
 * Flywheels run through the same VelocityPID + tuning gains as coords_auto,
 * so the speeds fitted here are the speeds TeleOp will actually hold.
 *
 * Scope: distance, flywheel speed, and hood position only. This OpMode does
 * not set or emulate a test voltage. VelocityPID still receives
 * tuning.voltagecomp from the tuning class, but LimelightDistance does not
 * read battery voltage or display voltage telemetry.
 *
 * Controls (gamepad2): A hold = spin flywheels, right trigger = feed (only at
 * speed), left trigger = outtake, Y = RPM manual/predicted toggle,
 * X = hood curve/manual toggle, dpad up/down = manual hood position +-0.02.
 */
@Config
@TeleOp
public class LimelightDistance extends OpMode {

    private Limelight3A limelight3A;
    private GoBildaPinpointDriver pinpoint;
    private Servo hoodServo;
    private VelocityPID leftshooterPID;
    private VelocityPID rightshooterPID;
    private DcMotorEx intake;
    private DcMotorEx transfer;

    private double distance;
    private double avgAreaPct;   // tuning input: avg per-fiducial area x100 (matches coords_auto)
    private final int[] targetTagIds = {30, 31, 32, 33, 34, 35, 36, 37};
    private double curveRPM;
    private double targetRPM;
    private double lastSpinTarget = -1000;  // last value sent to VelocityPID.setTarget()
    private double curveHoodPos;
    private double targetHoodPos;
    private String hoodMode = "CURVE";

    // Hood manual control (gamepad2): X toggles curve/manual, dpad up/down steps 0.02.
    private boolean hoodManual = false;
    private double manualHoodPos = 0.35;
    private boolean rpmManual = true;   // true = MANUAL_RPM, false = predicted curveRPM
    private String rpmMode = "MANUAL";
    private boolean prevX, prevUp, prevDown, prevA, prevY;

    // Flywheel-speed telemetry: spin-up time and steady-state average per A press.
    private final ElapsedTime spinTimer = new ElapsedTime();
    private boolean spinTiming = false;
    private double spinUpMs = -1;
    private double steadyVelSum = 0;
    private int steadySamples = 0;
    private double steadyAvgVel = 0;

    // Distance curve: distance = DIST_K * ta^DIST_EXP
    // (ta in percent 0-100, distance in inches)
    public static double DIST_K = 157.6;
    public static double DIST_EXP = -0.584;
    // Flywheel curve: rpm = VEL_A + VEL_B*d + VEL_C*d^2 (d in inches)
    // NOTE: these "RPM" values are flywheel ticks/s, same units as coords_auto targetvelo.
    public static double VEL_A = 880;
    public static double VEL_B = 2.71;
    public static double VEL_C = -0.00217;
    public static double MANUAL_RPM = 750;   // manual-mode flywheel speed; Y toggles manual/predicted

    // Hood curve: servoPos = HOOD_POS_A + HOOD_POS_B*d + HOOD_POS_C*d^2 (d in inches)
    // Servo position: 0.0 = hood straight, 0.7 = max bend.
    // PLACEHOLDER: flat 0.35 until fitted — replace with your Desmos fit.
    public static double HOOD_POS_A = 0.35;
    public static double HOOD_POS_B = 0.0;
    public static double HOOD_POS_C = 0.0;
    public static double MANUAL_HOOD_POS = -1;  // >=0 = fixed hood position from Dashboard, -1 = off
    public static double HOOD_SERVO_MIN = 0.0;
    public static double HOOD_SERVO_MAX = 0.7;

    // hood angle 0.7

    @Override
    public void init(){
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        hoodServo = hardwareMap.get(Servo.class, "hoodangle");
        hoodServo.setPosition(0.35);

        // Same VelocityPID + tuning gains as TeleOp, so bench speeds transfer.
        leftshooterPID = new VelocityPID(hardwareMap, "leftshoot", DcMotorEx.Direction.FORWARD, tuning.shootkp, tuning.shootki, tuning.shootkd, tuning.shootkf, tuning.shootmax, tuning.shootmin, tuning.voltagecomp);
        rightshooterPID = new VelocityPID(hardwareMap, "rightshoot", DcMotorEx.Direction.REVERSE, tuning.shootkp, tuning.shootki, tuning.shootkd, tuning.shootkf, tuning.shootmax, tuning.shootmin, tuning.voltagecomp);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        intake.setDirection(DcMotor.Direction.REVERSE);   // matches coords_auto
    }

    @Override
    public void start(){
        limelight3A.start();
    }

    @Override
    public void loop(){
        pinpoint.update();
        // updateRobotOrientation takes DEGREES; Pinpoint gives degrees here.
        limelight3A.updateRobotOrientation(pinpoint.getHeading(AngleUnit.DEGREES));

        // --- hood manual controls (gamepad2, same mapping as TeleOp shooter) ---
        boolean x = gamepad2.x;
        if (x && !prevX) hoodManual = !hoodManual;
        prevX = x;
        boolean up = gamepad2.dpad_up;
        if (up && !prevUp) manualHoodPos = clamp(manualHoodPos + 0.02, HOOD_SERVO_MIN, HOOD_SERVO_MAX);
        prevUp = up;
        boolean down = gamepad2.dpad_down;
        if (down && !prevDown) manualHoodPos = clamp(manualHoodPos - 0.02, HOOD_SERVO_MIN, HOOD_SERVO_MAX);
        prevDown = down;
        boolean y = gamepad2.y;
        if (y && !prevY) rpmManual = !rpmManual;
        prevY = y;
        rpmMode = rpmManual ? "MANUAL" : "PREDICTED";

        LLResult llResult = limelight3A.getLatestResult();
        boolean valid = (llResult != null && llResult.isValid());
        if (valid) {
            // Average the per-fiducial areas of the target tags (x100 to percent),
            // exactly as coords_auto does — so the distance fit made here
            // transfers to TeleOp/auto without an offset.
            double sumArea = 0;
            Set<Integer> seen = new HashSet<>();
            List<LLResultTypes.FiducialResult> fiducials = llResult.getFiducialResults();
            for (LLResultTypes.FiducialResult f : fiducials) {
                int id = f.getFiducialId();
                boolean target = false;
                for (int t : targetTagIds) if (t == id) target = true;
                if (target && seen.add(id)) sumArea += f.getTargetArea();
            }
            valid = !seen.isEmpty();
            if (valid) {
                avgAreaPct = sumArea / seen.size() * 100.0;
                distance = getDistanceFromTag(avgAreaPct);
                curveRPM = getVelocityFromDistance(distance);
                curveHoodPos = getHoodPosFromDistance(distance);
                targetRPM = rpmManual ? MANUAL_RPM : curveRPM;
            }
        }
        if (!valid) {
            // No tag: manual mode can still test-shoot at MANUAL_RPM;
            // predicted mode has no distance, so target is 0.
            targetRPM = rpmManual ? MANUAL_RPM : 0;
        }

        // --- hood position selection: Dashboard override > gamepad manual > curve ---
        if (MANUAL_HOOD_POS >= 0) {
            targetHoodPos = MANUAL_HOOD_POS;
            hoodMode = "DASHBOARD";
        } else if (hoodManual) {
            targetHoodPos = manualHoodPos;
            hoodMode = "MANUAL (dpad)";
        } else {
            targetHoodPos = curveHoodPos;
            hoodMode = "CURVE";
        }
        targetHoodPos = clamp(targetHoodPos, HOOD_SERVO_MIN, HOOD_SERVO_MAX);
        hoodServo.setPosition(targetHoodPos);

        // --- flywheels: hold gamepad2.a to spin at targetRPM through VelocityPID ---
        double spinTarget = gamepad2.a ? targetRPM : 0;
        // Only re-set the target on a real change (>5 ticks/s): setTarget()
        // resets the PID's I/D terms, so calling it every loop on Limelight
        // noise would keep wiping the integral.
        if (Math.abs(spinTarget - lastSpinTarget) > 5.0) {
            leftshooterPID.setTarget(spinTarget);
            rightshooterPID.setTarget(spinTarget);
            lastSpinTarget = spinTarget;
        }
        leftshooterPID.update();
        rightshooterPID.update();
        double avgVel = (leftshooterPID.velocity() + rightshooterPID.velocity()) / 2.0;
        boolean atSpeed = gamepad2.a && Math.abs(avgVel - targetRPM) < 50;

        // --- flywheel speed tracking: one measurement set per A press ---
        if (gamepad2.a && !prevA) {
            spinTimer.reset();
            spinTiming = true;
            spinUpMs = -1;
            steadyVelSum = 0;
            steadySamples = 0;
            steadyAvgVel = 0;
        }
        if (gamepad2.a) {
            if (spinTiming && atSpeed) {
                spinUpMs = spinTimer.milliseconds();
                spinTiming = false;
            }
            if (atSpeed) {
                steadyVelSum += avgVel;
                steadySamples++;
                steadyAvgVel = steadyVelSum / steadySamples;
            }
        }
        prevA = gamepad2.a;

        // --- feed: right trigger feeds only at speed (mirrors TeleOp gate) ---
        if (gamepad2.right_trigger > 0.1) {
            if (atSpeed) {
                intake.setPower(gamepad2.right_trigger);
                transfer.setPower(gamepad2.right_trigger);
            } else {
                intake.setPower(gamepad2.right_trigger);
                transfer.setPower(-gamepad2.right_trigger);
            }
        } else if (gamepad2.left_trigger > 0.1) {
            intake.setPower(-gamepad2.left_trigger);
            transfer.setPower(-gamepad2.left_trigger);
        } else {
            intake.setPower(0);
            transfer.setPower(0);
        }

        if (valid) {
            Pose3D botPose = llResult.getBotpose_MT2();
            telemetry.addData("Distance (in)", "%.1f", distance);
            telemetry.addData("Target x", "%.2f", llResult.getTx());
            telemetry.addData("Avg Area % (fit input)", "%.3f", avgAreaPct);
            telemetry.addData("Curve RPM", "%.0f", curveRPM);
            telemetry.addData("Curve Hood Pos", "%.3f", curveHoodPos);
            telemetry.addData("Botpose", botPose.toString());
        } else {
            telemetry.addLine("NO TARGET");
        }
        telemetry.addData("Target RPM", "%.0f", targetRPM);
        telemetry.addData("RPM Mode", rpmMode);
        telemetry.addData("PID target", "%.0f", lastSpinTarget);
        telemetry.addData("Flywheel L/R vel", "%.0f / %.0f", leftshooterPID.velocity(), rightshooterPID.velocity());
        telemetry.addData("Flywheel avg", "%.0f", avgVel);
        telemetry.addData("At speed", atSpeed);
        telemetry.addData("Vel error", "%.0f", targetRPM - avgVel);
        telemetry.addData("Spin-up ms", "%.0f", spinUpMs);
        telemetry.addData("Steady avg", "%.0f", steadyAvgVel);
        telemetry.addData("Hood Mode", hoodMode);
        telemetry.addData("Target Hood Pos", "%.3f", targetHoodPos);
        telemetry.update();
    }

    @Override
    public void stop(){
        leftshooterPID.stop();
        rightshooterPID.stop();
    }

    public double getDistanceFromTag(double ta){
        // ta is a PERCENTAGE (0-100): per-fiducial getTargetArea() gives 0-1,
        // averaged and multiplied by 100 above — same input coords_auto uses.
        return DIST_K * Math.pow(ta, DIST_EXP);
    }

    public double getVelocityFromDistance(double d){
        // Quadratic fit from bench testing: spin the flywheels to this speed
        // and the balls land in the CELL from distance d (inches).
        return VEL_A + VEL_B * d + VEL_C * d * d;
    }

    public double getHoodPosFromDistance(double d){
        // Quadratic fit from bench testing: hood servo position (0 = straight,
        // 0.7 = max bend) that centers the balls in the CELL from distance d,
        // at the curve flywheel speed.
        return clamp(HOOD_POS_A + HOOD_POS_B * d + HOOD_POS_C * d * d, HOOD_SERVO_MIN, HOOD_SERVO_MAX);
    }

    private double clamp(double v, double lo, double hi){
        return Math.max(lo, Math.min(hi, v));
    }
}
