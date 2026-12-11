package pedro_example;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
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
public class Case3 extends LinearOpMode {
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
    private static final double RAMP_POWER = -1.0;
    private static final long RAMP_EXTEND_MS = 3000;
    private static final long RAMP_RETRACT_MS = 3000;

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

    // Case3 shoots its preload, intakes the garden, then waits at the
    // shoot spot for the alliance partner to score 8 pollen on the
    // other side and tip the HIVE. If no tip is detected by this auto
    // time, the robot skips the remaining shots and just parks.
    // 5 s left on the 30 s auto clock: abandon scoring, go park.
    private static final double PARK_GUARD_SECONDS = 25.0;
    private static final double GARDEN_SPEED_IN_PER_SEC = 16.0;
    private static final double GARDEN_TIMEOUT_SECONDS = 6.0;
    private static final int GARDEN_DWELL_MS = 500;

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

    // Auto clock (AUTO is 30 s).
    private final ElapsedTime autoTimer = new ElapsedTime();

    private static final double TURRET_DEADBAND_DEG = 2.0;
    private static final double TURRET_MIN_ANGLE = -170; // degrees from the init position
    private static final double TURRET_MAX_ANGLE = 170;
    private static final double AIM_TIMEOUT_SECONDS = 2.0; // give up aiming after this
    private static final double TURRET_TX_SIGN = 1.0; // Dec 8 bench: -1 turned the wrong way
    private static final double SHOOT_TIME = 3.0;

    private static final double TURRET_ANGLE_SIGN = -1.0; // flip to +1 if turret rotates away from target
    private static final double TURRET_ANGLE_KP = 0.02;
    private static final double TURRET_ANGLE_MAX_POWER = 0.7;
    private static final double TURRET_ANGLE_TOL_DEG = 3.0;
    private static final double TURRET_ANGLE_TIMEOUT_SECONDS = 2.5;

    // Poses
    private final Pose startPose = p.of(34, 9.2764, 180); // Case1 start
    // FIELD-VERIFY: x = 3.10 is wall-overlap close for an 18-in robot
    // unless the pose origin is offset.
    private final Pose gardenEnd = p.of(9, 9.28, 180); // Case1 intakePose
    // Side flower (bottom flower) — FIELD-VERIFY alignment and contact.
    // West flower (0, 48.6): approach heading west. flowerPose center
    // 16.5 in from the wall mirrors Case1's tuned Flower distance
    // (144 - 127.5 = 16.5).
    private final Pose flowerApproach = p.of(32, 48.6, 180);
    private final Pose flowerPose = p.of(12, 48.6, 180);
    private final Pose park = p.of(9.8829, 95.8569, 0);

    private Path path2() { return line(gardenEnd, startPose).linear(gardenEnd, startPose); }
    private Path path1() { return line(startPose, flowerApproach).linear(startPose, flowerApproach); }
    private Path pathofFlower() { return line(flowerApproach, flowerPose).linear(flowerApproach, flowerPose); }
    private Path pathFlowerBack() { return line(flowerPose, startPose).linear(flowerPose, startPose); }
    private Path pathPark() { return line(startPose, park).linear(startPose, park); }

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

    private double clamp(double value, double min, double max) {
        return Math.min(Math.max(value, min), max);
    }

    private void setHoodServoPos(double physicalPos) {
        // hoodServo uses scaleRange(0, 0.7), so setPosition takes 0-1 input
        // while getHoodPosFromDistance returns physical servo position 0.0-0.7.
        hoodServo.setPosition(clamp(physicalPos, 0, 1));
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

    private boolean sawTagsBefore = false;

    private Command recordTyBefore() {
        return new BaseCommand() {
            @Override public void start() {
                if (detectedTagCount > 0) tyBefore = avgTy;
                sawTagsBefore = detectedTagCount > 0;
            }
            @Override public boolean done() { return true; }
        };
    }

    private Command checkTip() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();
            private double lowestTy = Double.MAX_VALUE;
            private int tagFrames = 0;

            @Override public void start() {
                timer.reset();
                lowestTy = Double.MAX_VALUE;
                tagFrames = 0;
            }

            @Override public void execute() {
                if (detectedTagCount > 0) {
                    tagFrames++;
                    if (avgTy < lowestTy) lowestTy = avgTy;
                }
            }

            @Override public boolean done() {
                if (timer.seconds() < 0.6) return false;
                boolean tyDropped = tagFrames > 0
                        && (tyBefore - lowestTy) > TIP_TY_DROP;
                boolean tagsGone = tagFrames == 0;
                hiveTipped = sawTagsBefore && (tyDropped || tagsGone);
                return true;
            }
        };
    }

    private Command gardenIntakeDrive() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();
            private double totalDistance;

            @Override
            public void start() {
                timer.reset();
                totalDistance = Math.hypot(gardenEnd.x() - startPose.x(), gardenEnd.y() - startPose.y());
                follower.hold(startPose);
            }

            @Override
            public void execute() {
                // Case1-identical: heading held constant at 180 the
                // whole garden run — no heading interpolation, so
                // the robot translates without rotating.
                double progress = totalDistance <= 0 ? 1.0
                        : clamp(timer.seconds() * GARDEN_SPEED_IN_PER_SEC / totalDistance, 0, 1);
                double x = startPose.x() + (gardenEnd.x() - startPose.x()) * progress;
                double y = startPose.y() + (gardenEnd.y() - startPose.y()) * progress;
                follower.hold(p.of(x, y, 180));
            }

            @Override
            public boolean done() {
                double dx = gardenEnd.x() - follower.pose().x();
                double dy = gardenEnd.y() - follower.pose().y();
                boolean arrived = Math.hypot(dx, dy) < 2.0;
                return (timer.seconds() * GARDEN_SPEED_IN_PER_SEC >= totalDistance && arrived)
                        || timer.seconds() > GARDEN_TIMEOUT_SECONDS;
            }

            @Override
            public void end(EndCondition endCondition) {
                follower.hold(gardenEnd);
            }
        };
    }

    private Command aimTurret() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();

            @Override
            public void start() {
                timer.reset();
                // TeleOp-identical: setTarget() is never called. The
                // CRservoPID target stays at its default 0, so
                // update(avgTx) drives avgTx -> 0 exactly as in
                // coords_auto.
            }

            @Override public void execute() {
                if (detectedTagCount > 0) {
                    setHoodServoPos(getHoodPosFromDistance(avgDistance));
                    lefthoodPID.update(avgTx);
                    righthoodPID.update(avgTx);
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

    /** Rotate the turret to a predetermined encoder angle, then stop. */
    private Command setTurretAngle(double targetDeg) {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();
            private double errDeg = 999;

            @Override public void start() { timer.reset(); errDeg = 999; }

            @Override public void execute() {
                errDeg = wrapDeg(targetDeg - turretAngle());
                double power = Math.abs(errDeg) < TURRET_ANGLE_TOL_DEG ? 0
                        : clamp(TURRET_ANGLE_SIGN * TURRET_ANGLE_KP * errDeg,
                        -TURRET_ANGLE_MAX_POWER, TURRET_ANGLE_MAX_POWER);
                lefthood.setPower(power);
                righthood.setPower(power);
            }

            @Override public boolean done() {
                return Math.abs(errDeg) < TURRET_ANGLE_TOL_DEG
                        || timer.seconds() > TURRET_ANGLE_TIMEOUT_SECONDS;
            }

            @Override public void end(EndCondition endCondition) {
                lefthood.setPower(0);
                righthood.setPower(0);
            }
        };
    }

    private double wrapDeg(double a) {
        while (a > 180) a -= 360;
        while (a < -180) a += 360;
        return a;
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
                transfer.setPower(-0.5);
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

    private Command extendRamp(double RAMP_EXTEND_MS) {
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

    private Command retractRamp(double RAMP_RETRACT_MS) {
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

    /**
     * Hold the park pose until the robot is settled in the loading zone.
     */
    private Command holdPark() {
        return new BaseCommand() {
            private final ElapsedTime timer = new ElapsedTime();

            @Override public void start() {
                timer.reset();
                follower.hold(park);
            }

            @Override public void execute() {
                follower.hold(park);
            }

            @Override public boolean done() {
                double dx = park.x() - follower.pose().x();
                double dy = park.y() - follower.pose().y();
                double headingErr = Math.abs(wrapDeg(park.heading() - follower.pose().heading()));
                boolean arrived = Math.hypot(dx, dy) < 2.0 && headingErr < 5.0;
                return arrived || timer.seconds() > 2.0;
            }
        };
    }

    private Command flowerTrip() {
        return sequential(
                deadline(waitMs(700), intakeElements()),
                deadline(retractRamp(500), intakeElements()),
                deadline(extendRamp(500), intakeElements()),
                deadline(retractRamp(2500), intakeElements())
        );
    }

    private boolean teammateTipped = false;

    private Command waitForTeammateTip() {
        return new BaseCommand() {
            private boolean baselineRecorded = false;

            @Override public void start() {
                baselineRecorded = false;
                teammateTipped = false;
            }

            @Override public void execute() {
                if (detectedTagCount > 0) {
                    if (!baselineRecorded) {
                        tyBefore = avgTy;
                        baselineRecorded = true;
                    } else if (Math.abs(avgTy - tyBefore) > TIP_TY_DROP) {
                        teammateTipped = true;
                    }
                }
            }

            @Override public boolean done() {
                // Ends on the teammate tip, or when 5 s are left on
                // the clock (then the park guard takes over).
                return teammateTipped || autoTimer.seconds() > PARK_GUARD_SECONDS;
            }
        };
    }

    private Command tippedSequence() {
        return sequential(
                waitForTeammateTip(),
                conditional(
                        () -> autoTimer.seconds() < PARK_GUARD_SECONDS,
                        sequential(
                                shootVolley(),
                                follow(follower, path1()),
                                deadline(extendRamp(3000), follow(follower, pathofFlower())),
                                flowerTrip(),
                                follow(follower, pathFlowerBack()),
                                conditional(
                                        () -> autoTimer.seconds() < PARK_GUARD_SECONDS,
                                        shootVolley(),
                                        waitMs(0)
                                )
                        ),
                        waitMs(0)
                ),
                follow(follower, pathPark()),
                holdPark()
        );
    }

    private Command notTippedSequence() {
        return sequential(
                follow(follower, pathPark()),
                holdPark()
        );
    }

    private Command autoRoutine() {
        return sequential(
                // 1) Shoot preload, then check our own tip (Case1 opening).
                recordTyBefore(),
                aimTurret(),
                spinUpShooter(TARGET_SHOOT_VELOCITY),
                shootElements(SHOOT_TIME),
                waitMs(1000),
                stopShooter(),
                checkTip(),

                // 2) Intake from the garden.
                deadline(gardenIntakeDrive(), intakeElements()),
                deadline(waitMs(GARDEN_DWELL_MS), intakeElements()),
                follow(follower, path2()),



                // 3) Our tip landed: wait for the teammate tip, then the
                //    flower sequence. No tip: shoot the garden pollen
                //    and park.
                conditional(() -> hiveTipped, tippedSequence(), notTippedSequence())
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
