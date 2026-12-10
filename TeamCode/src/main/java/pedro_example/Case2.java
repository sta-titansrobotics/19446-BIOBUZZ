package pedro_example;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.commands.Commands.conditional;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.BlockedBehavior;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Collections;
import java.util.HashSet;
import java.util.Set;

import biobuzz.subsystems.CRservoPID;
import biobuzz.subsystems.VelocityPID;
import biobuzz.tuning;

@Autonomous
public class Case2 extends LinearOpMode {
    private Follower follower;
    private final PoseFactory p = PoseFactory.degrees();

    // Subsystems & Hardware
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private CRServo leftExt;
    private CRServo rightExt;
    private VelocityPID leftshooterPID;
    private VelocityPID rightshooterPID;
    private Limelight3A limelight3A;
    private Servo hoodServo;

    // Fallback flywheel velocity (ticks/s) when no tag is visible, and the
    // hood servo position used in that case (0 = straight, 0.7 = max bend).
    private static final double TARGET_SHOOT_VELOCITY = 740;
    private static final double FALLBACK_HOOD_POS = 0.35;
    private static final double VELOCITY_TOLERANCE = 50;
    private static final double SPINUP_TIMEOUT_SECONDS = 3.0; // safeguard; replace with slowest measured spin-up + margin
    private double lastSpinTarget = -1000;
    private double spinTargetRPM = TARGET_SHOOT_VELOCITY;
    private double spinHoodPos = FALLBACK_HOOD_POS;
    private boolean spinTimedOut = false;

    // Ramp extension CR servos (same hardware as TeleOp: intake1/intake2).
    // CR servos have no position feedback here, so extend/retract are timed.
    // Measure full travel on the bench and set these times to reach the stops
    // without stalling hard against them.
    private static final double RAMP_POWER = 1.0; // Ethan Case1 value; sign/time unmeasured
    private static final long RAMP_EXTEND_MS = 300; // Ethan Case1 value; measure full travel
    private static final long RAMP_RETRACT_MS = 300; // Ethan Case1 value; measure full travel

    // Limelight
    private double avgTx = 0;
    private double avgTy = 0;
    private double avgDistance = 0;
    private double distance;
    private int detectedTagCount = 0;
    private double tyBefore = 0;
    private boolean hiveTipped = false;
    private static final double TIP_TY_DROP = 5.0; // degrees — MEASURE THIS on the bench
    private static final int[] TARGET_TAG_IDS = {30, 31, 32, 33, 34, 35, 36, 37};

    // Turret (same hardware as TeleOp: the two hood CR servos + the encoder)
    private CRServo lefthood;
    private CRServo righthood;
    private AnalogInput hoodEncoder;
    private CRservoPID lefthoodPID;
    private CRservoPID righthoodPID;
    private double lastAngles2;
    private double angle2;
    private double turretAngleDeg = 0;
    private double lastAimTarget = Double.NaN;

    // Auto clock for the second-flower time gate (AUTO is 30 s).
    private final ElapsedTime autoTimer = new ElapsedTime();
    private static final double TEAMMATE_TIP_WAIT_SECONDS = 15.0;
    private static final double HIVE_CENTER_X = 72.0;
    private static final double HIVE_CENTER_Y = 72.0;

    private static final double TURRET_DEADBAND_DEG = 2.0;
    private static final double TURRET_MIN_ANGLE = -170; // degrees from the init position
    private static final double TURRET_MAX_ANGLE = 170;
    private static final double AIM_TIMEOUT_SECONDS = 2.0; // give up aiming after this
    private static final double TURRET_TX_SIGN = 1.0; // Dec 8 bench: -1 turned the wrong way
    private static final double SHOOT_TIME = 3.0;

    // Poses (Ethan Case2). Top flower center x = 72 + 23.392 = 95.392 on the
    // top wall — FIELD-VERIFY flower x and approach clearance.
    private final Pose startPose = p.of(59.83, 132.536, 180);
    private final Pose flowerApproach = p.of(95.392, 108, 90);
    private final Pose flowerPose = p.of(95.392, 124, 90);
    private final Pose pose1Prob = p.of(10.05, 132.36, 180);
    private final Pose controlPose = p.of(58.98, 114.86, 180);
    private final Pose pose2Prob = p.of(10.05, 114.8, 180);
    private final Pose park = p.of(10.05, 114.8, 0);
    // Tunnel route under the HIVE center (x = 72) to the far side.
    // otherSidePose is the point-symmetric mirror of Case1 HiveTip2.
    // FIELD-VERIFY tunnel alignment/clearance and otherSidePose.
    private final Pose tunnelIn = p.of(72, 108, -90);
    private final Pose tunnelOut = p.of(72, 36, -90);
    private final Pose otherSidePose = p.of(100.77, 15.76, 180);

    private Path pathToFlowerApproach() { return line(startPose, flowerApproach).linear(startPose, flowerApproach); }
    private Path pathToFlower() { return line(flowerApproach, flowerPose).linear(flowerApproach, flowerPose); }
    private Path pathFlowerBack() { return line(flowerPose, flowerApproach).linear(flowerPose, flowerApproach); }
    private Path pathBackToStart() { return line(flowerApproach, startPose).linear(flowerApproach, startPose); }
    private Path path1() { return line(startPose, pose1Prob).linear(startPose, pose1Prob); }
    private Path path2() { return line(pose1Prob, controlPose).linear(pose1Prob, controlPose); }
    private Path path3() { return line(controlPose, pose2Prob).linear(controlPose, pose2Prob); }
    private Path pathPark() { return line(startPose, park).linear(startPose, park); }
    private Path pathTunnel1() { return line(startPose, tunnelIn).linear(startPose, tunnelIn); }
    private Path pathTunnel2() { return line(tunnelIn, tunnelOut).linear(tunnelIn, tunnelOut); }
    private Path pathTunnel3() { return line(tunnelOut, otherSidePose).linear(tunnelOut, otherSidePose); }
    private Path pathTunnelBack1() { return line(otherSidePose, tunnelOut).linear(otherSidePose, tunnelOut); }
    private Path pathTunnelBack2() { return line(tunnelOut, tunnelIn).linear(tunnelOut, tunnelIn); }
    private Path pathTunnelToPark() { return line(tunnelIn, park).linear(tunnelIn, park); }

    /**
     * Base Ivy Command implementation with sensible defaults.
     */
    private abstract static class BaseCommand implements Command {
        @Override public Set<Object> requirements() { return Collections.emptySet(); }
        @Override public int priority() { return 0; }
        @Override public InterruptedBehavior interruptedBehavior() { return InterruptedBehavior.END; }
        @Override public ConflictBehavior conflictBehavior() { return ConflictBehavior.CANCEL; }
        @Override public BlockedBehavior blockedBehavior() { return BlockedBehavior.CANCEL; }
        @Override public void start() {}
        @Override public void execute() {}
        @Override public boolean done() { return true; }
        @Override public void end(EndCondition endCondition) {}
    }

    /** Update the unwrapped turret angle once per loop. */
    private void updateTurretAngle() {
        double angles = hoodEncoder.getVoltage() / 3.3 * 360;
        double deltaAngle = angles - lastAngles2;
        if (deltaAngle < -180) deltaAngle += 360;
        else if (deltaAngle > 180) deltaAngle -= 360;
        angle2 += deltaAngle;
        lastAngles2 = angles;
        turretAngleDeg = angle2;
    }

    /** Turret yaw in degrees, continuous (unwrapped) from the analog encoder. */
    private double turretAngle() {
        return turretAngleDeg;
    }

    private void setTurretTarget(double target) {
        // CRservoPID.setTarget() resets I/D, so only re-send on a real change.
        if (Double.isNaN(lastAimTarget) || Math.abs(target - lastAimTarget) > 1.0) {
            lefthoodPID.setTarget(target);
            righthoodPID.setTarget(target);
            lastAimTarget = target;
        }
    }

    private double clamp(double value, double min, double max) {
        return Math.min(Math.max(value, min), max);
    }

    private void setHoodServoPos(double physicalPos) {
        // hoodServo uses scaleRange(0, 0.7), so setPosition takes 0-1 input
        // while getHoodPosFromDistance returns physical servo position 0.0-0.7.
        hoodServo.setPosition(clamp(physicalPos / 0.7, 0, 1));
    }

    private void applyShooterTargets(double fallbackRPM, boolean force) {
        boolean tagsVisible = detectedTagCount > 0 && avgDistance > 0;
        double newTarget = tagsVisible ? getVelocityFromDistance(avgDistance) : fallbackRPM;
        spinHoodPos = tagsVisible ? getHoodPosFromDistance(avgDistance) : FALLBACK_HOOD_POS;
        setHoodServoPos(spinHoodPos);

        // VelocityPID.setTarget() resets I/D terms, so only re-send on a real change.
        if (force || Math.abs(newTarget - lastSpinTarget) > 5) {
            leftshooterPID.setTarget(newTarget);
            rightshooterPID.setTarget(newTarget);
            lastSpinTarget = newTarget;
        }
        spinTargetRPM = newTarget;
    }

    public double getDistanceFromTag(double ta) {
        return 15.35684 * Math.pow(ta, -1.0311);
    }

    public double getVelocityFromDistance(double d) {
        double quad = 612 - 0.13 * d + 0.04 * d * d;
        double cubic = 456.30763 + 13.72828 * d - 0.24525 * d * d + 0.00144357 * d * d * d;

        if (d <= 50) {
            return quad;
        }
        if (d >= 84) {
            return cubic;
        }

        double u = d - 50;
        return 705.5 + 3.87 * u - 0.2428041367 * u * u + 0.0045341554 * u * u * u;
    }

    public double getHoodPosFromDistance(double d) {
        return clamp(0.284045 * Math.pow(1.00724, d), 0, 0.7);
    }

    private void updateLimelight() {
        if (limelight3A == null) return;
        LLResult result = limelight3A.getLatestResult();
        if (result == null || !result.isValid()) {
            detectedTagCount = 0;
            avgTx = 0;
            avgTy = 0;
            avgDistance = 0;
            distance = 0;
            return;
        }
        double sumTx = 0;
        double sumTy = 0;
        double sumArea = 0;
        Set<Integer> seen = new HashSet<>();
        for (LLResultTypes.FiducialResult f : result.getFiducialResults()) {
            int id = f.getFiducialId();
            boolean target = false;
            for (int t : TARGET_TAG_IDS) if (t == id) target = true;
            if (target && seen.add(id)) {
                sumTx += f.getTargetXDegrees();
                sumTy += f.getTargetYDegrees();
                sumArea += f.getTargetArea();
            }
        }
        detectedTagCount = seen.size();
        if (detectedTagCount > 0) {
            avgTx = sumTx / detectedTagCount;
            avgTy = sumTy / detectedTagCount;
            // The SDK gives target area as 0-1; the formula needs 0-100.
            avgDistance = getDistanceFromTag(sumArea / detectedTagCount * 100.0);
            distance = avgDistance;
        } else {
            avgTx = 0;
            avgTy = 0;
            avgDistance = 0;
            distance = 0;
        }
    }

    private Command recordTyBefore() {
        return new BaseCommand() {
            @Override public void start() {
                if (detectedTagCount > 0) tyBefore = avgTy;
            }
            @Override public boolean done() { return true; }
        };
    }

    private Command checkTip() {
        return new BaseCommand() {
            @Override public void start() {
                // The HIVE rotates ~30 deg when it tips, so the tags' ty
                // drops. Compare against the pre-volley ty recorded by
                // recordTyBefore(). No tags visible -> no measurement, so
                // default to "not tipped" and shoot volley 2. A lost tag
                // is NOT a tip.
                hiveTipped = detectedTagCount > 0
                        && (tyBefore - avgTy) > TIP_TY_DROP;
            }
            @Override public boolean done() { return true; }
        };
    }

    private Command aimTurret() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();

            @Override
            public void start() {
                timer.reset();
                // Tag's absolute angle = current turret angle + tx.
                // TURRET_TX_SIGN flips the aim if the turret turns away.
                lastAimTarget = Double.NaN;
                double target = clamp(turretAngle() + TURRET_TX_SIGN * avgTx, TURRET_MIN_ANGLE, TURRET_MAX_ANGLE);
                setTurretTarget(target);
            }

            @Override public void execute() {
                if (detectedTagCount > 0) {
                    if (Math.abs(avgTx) > TURRET_DEADBAND_DEG) {
                        double target = clamp(turretAngle() + TURRET_TX_SIGN * avgTx, TURRET_MIN_ANGLE, TURRET_MAX_ANGLE);
                        setTurretTarget(target);
                    }
                    lefthoodPID.update(turretAngle());
                    righthoodPID.update(turretAngle());
                } else {
                    lefthoodPID.stop();
                    righthoodPID.stop();
                    lefthood.setPower(0);
                    righthood.setPower(0);
                }
            }

            @Override
            public boolean done() {
                return (detectedTagCount > 0 && Math.abs(avgTx) < TURRET_DEADBAND_DEG)
                        || timer.seconds() > AIM_TIMEOUT_SECONDS;
            }

            @Override
            public void end(EndCondition endCondition) {
                lefthoodPID.stop();
                righthoodPID.stop();
                lefthood.setPower(0);
                righthood.setPower(0);
            }
        };
    }

    /**
     * Spin up the flywheels and set the hood servo position from the Limelight
     * distance, then wait until the flywheels are within tolerance.
     * Falls back to the preset velocity/hood position when no tag is visible.
     */
    private Command spinUpShooter(double fallbackRPM) {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();

            @Override
            public void start() {
                timer.reset();
                spinTimedOut = false;
                applyShooterTargets(fallbackRPM, true);
            }

            @Override
            public void execute() {
                // Refresh distance-based velocity/hood while spinning up, but
                // applyShooterTargets only re-sends PID targets on >5 ticks/s change.
                applyShooterTargets(fallbackRPM, false);
            }

            @Override
            public boolean done() {
                double avgVelo = (leftshooterPID.velocity() + rightshooterPID.velocity()) / 2.0;
                if (Math.abs(spinTargetRPM - avgVelo) < VELOCITY_TOLERANCE) {
                    return true;
                }
                if (timer.seconds() > SPINUP_TIMEOUT_SECONDS) {
                    spinTimedOut = true;
                    return true;
                }
                return false;
            }
        };
    }

    /**
     * Command to run intake and transfer to feed elements into the shooter for a specified duration.
     */
    private Command shootElements(double durationSeconds) {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();

            @Override
            public void start() {
                timer.reset();
                intake.setPower(0.6);
                transfer.setPower(0.4);
            }

            @Override
            public void execute() {
                double avgVelo = (leftshooterPID.velocity() + rightshooterPID.velocity()) / 2.0;
                boolean atSpeed = Math.abs(spinTargetRPM - avgVelo) < VELOCITY_TOLERANCE;
                intake.setPower(0.6);
                transfer.setPower(atSpeed ? 0.4 : -0.3);
            }

            @Override
            public boolean done() {
                return timer.seconds() >= durationSeconds;
            }

            @Override
            public void end(EndCondition endCondition) {
                intake.setPower(0.0);
                transfer.setPower(0.0);
            }
        };
    }

    /**
     * Intake that runs until it is cancelled. Used inside a deadline() group
     * with a path: it starts when the path starts, and its end() stops the
     * motors when the path finishes. done() must return false — the base
     * class returns true, which would end the intake on the first tick.
     */
    Command intakeElements() {
        return new BaseCommand() {
            @Override
            public void start() {
                intake.setPower(1);
                transfer.setPower(1);
            }

            @Override
            public boolean done() {
                return false;
            }

            @Override
            public void end(EndCondition endCondition) {
                intake.setPower(0.0);
                transfer.setPower(0.0);
            }
        };
    }

    private Command extendRamp() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();

            @Override
            public void start() {
                timer.reset();
                leftExt.setPower(RAMP_POWER);
                rightExt.setPower(RAMP_POWER);
            }

            @Override
            public boolean done() {
                return timer.milliseconds() >= RAMP_EXTEND_MS;
            }

            @Override
            public void end(EndCondition endCondition) {
                leftExt.setPower(0);
                rightExt.setPower(0);
            }
        };
    }

    private Command retractRamp() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();

            @Override
            public void start() {
                timer.reset();
                leftExt.setPower(-RAMP_POWER);
                rightExt.setPower(-RAMP_POWER);
            }

            @Override
            public boolean done() {
                return timer.milliseconds() >= RAMP_RETRACT_MS;
            }

            @Override
            public void end(EndCondition endCondition) {
                leftExt.setPower(0);
                rightExt.setPower(0);
            }
        };
    }

    /**
     * Command to stop shooter flywheels and intake/transfer.
     */
    private Command stopShooter() {
        return new BaseCommand() {
            @Override
            public void start() {
                leftshooterPID.stop();
                rightshooterPID.stop();
                lastSpinTarget = 0;
                intake.setPower(0.0);
                transfer.setPower(0.0);
                leftExt.setPower(0.0);
                rightExt.setPower(0.0);
            }

            @Override
            public boolean done() {
                return true;
            }
        };
    }

    private Command shootVolley() {
        return sequential(
                aimTurret(),
                spinUpShooter(TARGET_SHOOT_VELOCITY),
                shootElements(SHOOT_TIME),
                stopShooter()
        );
    }

    private Command waitForTeammateTip() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();
            private boolean baselineSet = false;

            @Override
            public void start() {
                timer.reset();
                hiveTipped = false;
                if (detectedTagCount > 0) {
                    tyBefore = avgTy;
                    baselineSet = true;
                }
            }

            @Override
            public void execute() {
                if (!baselineSet && detectedTagCount > 0) {
                    tyBefore = avgTy;
                    baselineSet = true;
                    return;
                }
                // HIVE state change = ty jump in either direction. If bench
                // data shows our-side-up has one specific sign, restrict this
                // to that signed comparison.
                if (baselineSet && detectedTagCount > 0
                        && Math.abs(avgTy - tyBefore) > TIP_TY_DROP) {
                    hiveTipped = true;
                }
            }

            @Override
            public boolean done() {
                return hiveTipped || timer.seconds() > TEAMMATE_TIP_WAIT_SECONDS;
            }
        };
    }

    private Command preAimToHive() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();
            private double target;

            @Override
            public void start() {
                timer.reset();
                double bearingDeg = Math.toDegrees(Math.atan2(
                        HIVE_CENTER_Y - follower.pose().y(),
                        HIVE_CENTER_X - follower.pose().x()));
                double robotHeadingDeg = Math.toDegrees(follower.pose().heading());
                double rel = bearingDeg - robotHeadingDeg;
                while (rel > 180) rel -= 360;
                while (rel < -180) rel += 360;
                target = clamp(turretAngle() + rel, TURRET_MIN_ANGLE, TURRET_MAX_ANGLE);
                lastAimTarget = Double.NaN;
                setTurretTarget(target);
            }

            @Override
            public void execute() {
                lefthoodPID.update(turretAngle());
                righthoodPID.update(turretAngle());
            }

            @Override
            public boolean done() {
                return Math.abs(target - turretAngle()) < 3.0
                        || timer.seconds() > AIM_TIMEOUT_SECONDS;
            }

            @Override
            public void end(EndCondition endCondition) {
                lefthoodPID.stop();
                righthoodPID.stop();
                lefthood.setPower(0);
                righthood.setPower(0);
            }
        };
    }

    private Command flowerIntakeTrip() {
        return sequential(
                follow(follower, pathToFlowerApproach()),
                extendRamp(),
                deadline(follow(follower, pathToFlower()), intakeElements()),
                deadline(waitMs(900), intakeElements()),
                retractRamp(),
                follow(follower, pathFlowerBack()),
                follow(follower, pathBackToStart())
        );
    }

    private Command holdPark() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();

            @Override
            public void start() {
                timer.reset();
                follower.hold(park);
            }

            @Override
            public boolean done() {
                double dist = Math.hypot(park.x() - follower.pose().x(),
                        park.y() - follower.pose().y());
                double headingErr = Math.abs(Math.toDegrees(follower.pose().heading())
                        - Math.toDegrees(park.heading()));
                while (headingErr > 180) headingErr = Math.abs(headingErr - 360);
                return (dist < 2.0 && headingErr < 5.0) || timer.seconds() > 2.0;
            }
        };
    }

    private Command autoRoutine() {
        return sequential(
                // Turret is manually turned to the HIVE before auto starts.
                // Wait for the teammate to tip the HIVE (ty jump), max 15 s.
                waitForTeammateTip(),

                conditional(
                        () -> hiveTipped,
                        sequential(
                                // HIVE is up on our side: run our sequence.
                                shootVolley(),
                                flowerIntakeTrip(),
                                shootVolley(),
                                deadline(follow(follower, path1()), intakeElements()),
                                follow(follower, path2()),
                                // Second zone: teleop start positioning, intake
                                // off so auto cannot end controlling >4 elements.
                                follow(follower, path3()),
                                holdPark()
                        ),
                        sequential(
                                // No tip in 15 s: tunnel to the other side,
                                // shoot, tunnel back, park.
                                follow(follower, pathTunnel1()),
                                follow(follower, pathTunnel2()),
                                follow(follower, pathTunnel3()),
                                preAimToHive(),
                                race(waitUntil(() -> detectedTagCount > 0), waitMs(1500)),
                                shootVolley(),
                                follow(follower, pathTunnelBack1()),
                                follow(follower, pathTunnelBack2()),
                                follow(follower, pathTunnelToPark()),
                                holdPark()
                        )
                )
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Drivetrain & PedroPathing Follower setup
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        // Mechanisms initialization
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        leftExt = hardwareMap.get(CRServo.class, "intake1");
        rightExt = hardwareMap.get(CRServo.class, "intake2");
        rightExt.setDirection(CRServo.Direction.REVERSE); // matches TeleOp
        leftExt.setPower(0);
        rightExt.setPower(0);
        hoodServo = hardwareMap.get(Servo.class, "hoodangle");
        hoodServo.scaleRange(0, 0.7);
        setHoodServoPos(FALLBACK_HOOD_POS);

        // Turret
        lefthood = hardwareMap.get(CRServo.class, "lefthood");
        righthood = hardwareMap.get(CRServo.class, "righthood");
        hoodEncoder = hardwareMap.get(AnalogInput.class, "encoder");
        // The constructor sets the servo direction to FORWARD (same as TeleOp),
        // overriding any setDirection done before it.
        lefthoodPID = new CRservoPID(hardwareMap, "lefthood", DcMotorEx.Direction.FORWARD,
                tuning.hoodkp, tuning.hoodki, tuning.hoodkd);
        righthoodPID = new CRservoPID(hardwareMap, "righthood", DcMotorEx.Direction.FORWARD,
                tuning.hoodkp, tuning.hoodki, tuning.hoodkd);
        // Seed the unwrapper so the turret angle reads 0 at the init position.
        lastAngles2 = hoodEncoder.getVoltage() / 3.3 * 360;
        angle2 = 0;

        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
        limelight3A.start();

        intake.setDirection(DcMotorEx.Direction.REVERSE);

        // Flywheel directions match TeleOp (left FORWARD, right REVERSE) —
        // this file previously had them flipped, which would spin the
        // flywheels backward in auto.
        leftshooterPID = new VelocityPID(hardwareMap, "leftshoot", DcMotorEx.Direction.FORWARD,
                tuning.shootkp, tuning.shootki, tuning.shootkd, tuning.shootkf, tuning.shootmax, tuning.shootmin, tuning.voltagecomp);
        rightshooterPID = new VelocityPID(hardwareMap, "rightshoot", DcMotorEx.Direction.REVERSE,
                tuning.shootkp, tuning.shootki, tuning.shootkd, tuning.shootkf, tuning.shootmax, tuning.shootmin, tuning.voltagecomp);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        autoTimer.reset();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            updateTurretAngle();
            updateLimelight();
            Scheduler.execute();

            // Continuously update shooter Velocity PIDs
            leftshooterPID.update();
            rightshooterPID.update();

            double shooterAvg = (leftshooterPID.velocity() + rightshooterPID.velocity()) / 2.0;

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Flywheel Velocity Avg", "%.1f", shooterAvg);
            telemetry.addData("Left Shooter Velocity", "%.1f", leftshooterPID.velocity());
            telemetry.addData("Right Shooter Velocity", "%.1f", rightshooterPID.velocity());
            telemetry.addData("Tags", detectedTagCount);
            telemetry.addData("Avg TX", "%.2f", avgTx);
            telemetry.addData("Avg TY", "%.2f", avgTy);
            telemetry.addData("Avg Distance", "%.1f", avgDistance);
            telemetry.addData("Target Velo", "%.0f", spinTargetRPM);
            telemetry.addData("Hood servo pos", "%.3f", spinHoodPos);
            telemetry.addData("Hood send", "%.3f", clamp(spinHoodPos / 0.7, 0, 1));
            telemetry.addData("Spin timed out", spinTimedOut);
            telemetry.addData("TY before", "%.2f", tyBefore);
            telemetry.addData("HIVE tipped", hiveTipped);
            telemetry.addData("Turret angle", "%.1f", turretAngle());
            telemetry.addData("Auto time", "%.1f", autoTimer.seconds());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}
