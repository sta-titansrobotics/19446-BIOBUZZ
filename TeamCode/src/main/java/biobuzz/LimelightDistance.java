package biobuzz;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

import biobuzz.subsystems.CRservoPID;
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
 * ADAPTED TO coords_auto (Dec 10, 2026): distance, velocity, and hood
 * functions are byte-identical to coords_auto's getDistanceFromTag /
 * getVelocityFromDistance / getHoodPosFromDistance, the hood servo uses the
 * same scaleRange(0, 0.7) + clamp(pos / 0.7, 0, 1) send, the feed gate and
 * no-tag fallback match coords_auto, and curve-mode dpad adjusts hoodTrim
 * exactly like TeleOp. Bench PREDICTED therefore tests the exact TeleOp
 * shooter. NOTE: coords_auto runs the black cubic only; the autos run the
 * smooth combined curve (60 in: 709 vs 724) — swap both to smooth together
 * after shot groups lock the numbers.
 *
 * Tune in this order (tape measure = ground truth):
 *   1. Distance: record (Avg Area %, taped distance) -> Desmos power fit
 *      y1 ~ a*x1^b -> DIST_K=a, DIST_EXP=b.
 *   2. Velocity: at each taped distance, find the flywheel speed that lands balls
 *      in the CELL -> Desmos cubic -> VEL_C0..VEL_C3.
 *   3. Hood: at each distance (velocity on the curve), step the servo position
 *      until the group centers -> Desmos exponential -> HOOD_K, HOOD_BASE.
 * Dashboard edits reset on app restart, so write finals into the code.
 *
 * Flywheels run through the same VelocityPID + tuning gains as coords_auto,
 * so the speeds fitted here are the speeds TeleOp will actually hold.
 *
 * Scope: distance, flywheel speed, hood position, and turret auto-aim
 * (added Dec 10, 2026 at Ethan's request). This OpMode does
 * not set or emulate a test voltage. VelocityPID still receives
 * tuning.voltagecomp from the tuning class, but LimelightDistance does not
 * read battery voltage or display voltage telemetry.
 *
 * Controls (gamepad2): A hold = spin flywheels, right trigger = feed (only at
 * speed; transfer holds at -0.5 until at speed, same as coords_auto),
 * left trigger = intake in / transfer hold, B = outtake (coords_auto uses Y;
 * bench Y toggles RPM manual/predicted), X = hood curve/manual toggle,
 * dpad up/down = hoodTrim +-0.02 in curve mode, manual hood +-0.02 in manual mode.
 * Turret: auto-aim ON by default, coords_auto form update(avgTx)
 * (robot-proven; the setTarget position form aimed the wrong way with
 * tuning's negative hood gains). Aims whenever HIVE tags are visible;
 * left bumper toggles aim on/off; with aim off, left stick x drives the
 * turret manually (deadbanded). Feed requires at-speed AND aimed
 * (|Avg TX| < 3 deg) while aim is on, so shot groups are not wasted
 * on misaimed feeds.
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
    private CRServo lefthood;
    private CRServo righthood;
    private CRservoPID lefthoodPID;
    private CRservoPID righthoodPID;
    private AnalogInput hoodvolt;

    // Turret auto-aim state (same math as coords_auto's fixed aim block).
    private double avgTx = 0;
    private double avgTy = 0;
    private int detectedTagCount = 0;
    private double lastAngles2;
    private double angle2;
    private double hoodStart;
    private double turretNow = 0;
    private boolean turretTargetSet = false;
    private double turretTargetDeg = 0;
    private boolean aimEnabled = true;
    private boolean aimed = false;
    private boolean prevLB;
    private boolean prevAimActive = false;
    private boolean prevAimed = false;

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
    private double hoodTrim = 0;   // curve-mode dpad trim, same as coords_auto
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
    // STARTING GUESS ONLY — replace after Step 1. Do not zero these:
    // DIST_K=0 makes distance 0; DIST_EXP=0 makes distance constant.
    public static double DIST_K = 15.35684;
    public static double DIST_EXP = -1.0311;
    // Flywheel curve (coords_auto cubic): velo = C0 + C1*d + C2*d^2 + C3*d^3
    // NOTE: these "RPM" values are flywheel ticks/s, same units as coords_auto targetvelo.
    // Do not zero all four: predicted target becomes 0 and At speed can read
    // true with wheels stopped.
    public static double VEL_C0 = 456.30763;
    public static double VEL_C1 = 13.72828;
    public static double VEL_C2 = -0.24525;
    public static double VEL_C3 = 0.00144357;
    public static double MANUAL_RPM = 750;   // manual-mode flywheel speed; Y toggles manual/predicted

    // Hood curve (coords_auto exponential): servoPos = HOOD_K * HOOD_BASE^d
    // Servo position: 0.0 = hood straight, 0.7 = max bend.
    public static double HOOD_K = 0.284045;
    public static double HOOD_BASE = 1.00724;
    public static double MANUAL_HOOD_POS = -1;  // >=0 = fixed hood position from Dashboard, -1 = off
    public static double HOOD_SERVO_MIN = 0.0;
    public static double HOOD_SERVO_MAX = 0.7;
    // Turret aim: refresh target when |Avg TX| exceeds the deadband.
    public static double AIM_DEADBAND_DEG = 2.0;
    public static double AIM_FEED_GATE_DEG = 3.0;
    public static double TURRET_MIN_ANGLE = -170;
    public static double TURRET_MAX_ANGLE = 170;
    // Aim tuning (Dashboard-editable). Defaults = exact coords_auto behavior:
    // update(avgTx) with CRservoPID target 0 drives avgTx -> 0.
    // TURRET_TX_SIGN: flip to -1 only if |Avg TX| grows when aiming.
    // TURRET_ZERO_OFFSET_DEG: settled Avg TX when the turret stops off-center.
    public static double TURRET_TX_SIGN = 1.0;
    public static double TURRET_ZERO_OFFSET_DEG = 0.0;

    @Override
    public void init(){
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        hoodServo = hardwareMap.get(Servo.class, "hoodangle");
        hoodServo.scaleRange(0, 0.7);   // same as coords_auto
        hoodServo.setPosition(clamp(0.35 / 0.7, 0, 1));

        // Same VelocityPID + tuning gains as TeleOp, so bench speeds transfer.
        leftshooterPID = new VelocityPID(hardwareMap, "leftshoot", DcMotorEx.Direction.FORWARD, tuning.shootkp, tuning.shootki, tuning.shootkd, tuning.shootkf, tuning.shootmax, tuning.shootmin, tuning.voltagecomp);
        rightshooterPID = new VelocityPID(hardwareMap, "rightshoot", DcMotorEx.Direction.REVERSE, tuning.shootkp, tuning.shootki, tuning.shootkd, tuning.shootkf, tuning.shootmax, tuning.shootmin, tuning.voltagecomp);

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        intake.setDirection(DcMotor.Direction.REVERSE);   // matches coords_auto

        // Turret auto-aim hardware (same names/gains as coords_auto).
        lefthood = hardwareMap.get(CRServo.class, "lefthood");
        righthood = hardwareMap.get(CRServo.class, "righthood");
        lefthoodPID = new CRservoPID(hardwareMap, "lefthood", DcMotorEx.Direction.FORWARD, tuning.hoodkp, tuning.hoodki, tuning.hoodkd);
        righthoodPID = new CRservoPID(hardwareMap, "righthood", DcMotorEx.Direction.FORWARD, tuning.hoodkp, tuning.hoodki, tuning.hoodkd);
        hoodvolt = hardwareMap.get(AnalogInput.class, "encoder");
        lastAngles2 = hoodvolt.getVoltage() / 3.3 * 360;
        angle2 = lastAngles2;
        hoodStart = angle2;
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
        if (up && !prevUp) {
            if (hoodManual) manualHoodPos = clamp(manualHoodPos + 0.02, HOOD_SERVO_MIN, HOOD_SERVO_MAX);
            else hoodTrim = clamp(hoodTrim + 0.02, -0.15, 0.15);
        }
        prevUp = up;
        boolean down = gamepad2.dpad_down;
        if (down && !prevDown) {
            if (hoodManual) manualHoodPos = clamp(manualHoodPos - 0.02, HOOD_SERVO_MIN, HOOD_SERVO_MAX);
            else hoodTrim = clamp(hoodTrim - 0.02, -0.15, 0.15);
        }
        prevDown = down;
        boolean y = gamepad2.y;
        if (y && !prevY) rpmManual = !rpmManual;
        prevY = y;
        boolean lb = gamepad2.left_bumper;
        if (lb && !prevLB) aimEnabled = !aimEnabled;
        prevLB = lb;
        rpmMode = rpmManual ? "MANUAL" : "PREDICTED";

        LLResult llResult = limelight3A.getLatestResult();
        boolean valid = (llResult != null && llResult.isValid());
        if (valid) {
            // Average the per-fiducial areas of the target tags (x100 to percent),
            // exactly as coords_auto does — so the distance fit made here
            // transfers to TeleOp/auto without an offset.
            double sumArea = 0;
            double sumTx = 0;
            double sumTy = 0;
            Set<Integer> seen = new HashSet<>();
            List<LLResultTypes.FiducialResult> fiducials = llResult.getFiducialResults();
            for (LLResultTypes.FiducialResult f : fiducials) {
                int id = f.getFiducialId();
                boolean target = false;
                for (int t : targetTagIds) if (t == id) target = true;
                if (target && seen.add(id)) {
                    sumArea += f.getTargetArea();
                    sumTx += f.getTargetXDegrees();
                    sumTy += f.getTargetYDegrees();
                }
            }
            valid = !seen.isEmpty();
            detectedTagCount = seen.size();
            if (valid) {
                avgTx = sumTx / seen.size();
                avgTy = sumTy / seen.size();
                avgAreaPct = sumArea / seen.size() * 100.0;
                distance = getDistanceFromTag(avgAreaPct);
                curveRPM = getVelocityFromDistance(distance);
                curveHoodPos = clamp(getHoodPosFromDistance(distance) + hoodTrim, HOOD_SERVO_MIN, HOOD_SERVO_MAX);
                targetRPM = rpmManual ? MANUAL_RPM : curveRPM;
            }
        }
        if (!valid) {
            detectedTagCount = 0;
            avgTx = 0;
            avgTy = 0;
            // No tag: same fallback as coords_auto — predicted mode uses
            // tuning.targetvelo; manual mode uses MANUAL_RPM.
            targetRPM = rpmManual ? MANUAL_RPM : tuning.targetvelo;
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
        // scaleRange(0, 0.7) is set in init, so send the converted value,
        // exactly like coords_auto.
        hoodServo.setPosition(clamp(targetHoodPos / 0.7, 0, 1));

        // --- turret auto-aim: coords_auto form (robot-proven Dec 10) ---
        // CRservoPID target defaults to 0, so update(avgTx) drives the aim
        // error avgTx -> 0 directly. With tuning's negative hood gains this
        // is the sign that works on the robot; the setTarget(turretNow+tx)
        // position form drove the turret the wrong way. TURRET_TX_SIGN /
        // TURRET_ZERO_OFFSET_DEG default to the exact coords_auto behavior.
        turretNow = hoodangle() - hoodStart;   // telemetry only now
        boolean aimActive = aimEnabled && valid && detectedTagCount > 0;
        if (aimActive && !prevAimActive) {
            // Fresh aim: reset I/D (setTarget(0) keeps the coords_auto
            // target-0 behavior). Without this, integral accumulated
            // while tags were visible during setup winds up and the
            // turret drives the wrong way until it unwinds. coords_auto
            // gets this fresh start implicitly when X toggles autohood on.
            lefthoodPID.setTarget(0);
            righthoodPID.setTarget(0);
        }
        prevAimActive = aimActive;
        if (aimActive) {
            double aimError = TURRET_TX_SIGN * (avgTx - TURRET_ZERO_OFFSET_DEG);
            lefthoodPID.update(aimError);
            righthoodPID.update(aimError);
            aimed = Math.abs(avgTx) < AIM_FEED_GATE_DEG;
            if (aimed && !prevAimed) {
                // Dump accumulated integral at center so it cannot push
                // the turret past the target and oscillate.
                lefthoodPID.setTarget(0);
                righthoodPID.setTarget(0);
            }
            prevAimed = aimed;
        } else {
            aimed = false;
            prevAimed = false;
            lefthoodPID.stop();
            righthoodPID.stop();
            double turretStick = deadband(gamepad2.left_stick_x, 0.08);
            lefthood.setPower(turretStick);
            righthood.setPower(turretStick);
        }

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

        // --- feed: identical to coords_auto ---
        // Right trigger feeds only at speed; until then transfer holds at -0.5.
        // Left trigger intakes with transfer holding. Outtake is on B here
        // (coords_auto uses Y, but bench Y toggles RPM manual/predicted).
        boolean feedReady = atSpeed && (!aimEnabled || aimed);
        if (gamepad2.right_trigger > 0.1) {
            if (feedReady) {
                intake.setPower(gamepad2.right_trigger);
                transfer.setPower(gamepad2.right_trigger);
            } else {
                intake.setPower(gamepad2.right_trigger);
                transfer.setPower(-0.5);
            }
        } else if (gamepad2.left_trigger > 0.1) {
            intake.setPower(gamepad2.left_trigger);
            transfer.setPower(-0.5);
        } else if (gamepad2.b) {
            intake.setPower(-1);
            transfer.setPower(-1);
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
        telemetry.addData("Hood send (scaled)", "%.3f", clamp(targetHoodPos / 0.7, 0, 1));
        telemetry.addData("Hood trim", "%.2f", hoodTrim);
        telemetry.addData("Aim", aimEnabled ? "AUTO" : "MANUAL (LB toggles)");
        telemetry.addData("Avg TX", "%.2f", avgTx);
        telemetry.addData("Turret angle", "%.1f", turretNow);
        telemetry.addData("Turret power", "%.2f", lefthood.getPower());
        telemetry.addData("Aimed", aimed);
        telemetry.addData("Feed ready", feedReady);
        telemetry.update();
    }

    @Override
    public void stop(){
        leftshooterPID.stop();
        rightshooterPID.stop();
        // CRservoPID.stop() does not cut power — set it explicitly.
        lefthood.setPower(0);
        righthood.setPower(0);
    }

    private double hoodangle() {
        double angles = hoodvolt.getVoltage() / 3.3 * 360;
        double deltaAngle = angles - lastAngles2;
        if (deltaAngle < -180) deltaAngle += 360;
        else if (deltaAngle > 180) deltaAngle -= 360;
        angle2 += deltaAngle;
        lastAngles2 = angles;
        return angle2;
    }

    private double deadband(double v, double d) {
        return Math.abs(v) < d ? 0 : v;
    }

    public double getDistanceFromTag(double ta){
        // ta is a PERCENTAGE (0-100): per-fiducial getTargetArea() gives 0-1,
        // averaged and multiplied by 100 above — same input coords_auto uses.
        return DIST_K * Math.pow(ta, DIST_EXP);
    }

    public double getVelocityFromDistance(double d){
        // coords_auto cubic, identical coefficients.
        return VEL_C0 + VEL_C1 * d + VEL_C2 * d * d + VEL_C3 * d * d * d;
    }

    public double getHoodPosFromDistance(double d){
        // coords_auto exponential, identical coefficients.
        return clamp(HOOD_K * Math.pow(HOOD_BASE, d), HOOD_SERVO_MIN, HOOD_SERVO_MAX);
    }

    private double clamp(double v, double lo, double hi){
        return Math.max(lo, Math.min(hi, v));
    }
}
