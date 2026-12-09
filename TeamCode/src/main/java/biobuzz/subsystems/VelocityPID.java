package biobuzz.subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;


/**
 * basic dcmotor pid control for velocity targets with CSV logging and FTC Dashboard graphing support.
 * usage:
 *
 * private VelocityPID velocitypid;
 * velocitypid = new VelocityPID(*insert params here*);
 * velocitypid.function(params);
 */
public class VelocityPID {
    private DcMotor motor;
    private VoltageSensor voltageSensor;
    private String motorName;

    // PID State Variables
    double preverr = 0;
    double previous = 0;
    double velocity = 0;
    private double deriv = 0;
    private double integ = 0;
    private double target = 0;
    private double voltage_compensation = 0;


    private ElapsedTime timer = new ElapsedTime();
    private ElapsedTime logTimer = new ElapsedTime();
    private double kp, ki, kd, kf, max, min;

    private StringBuilder csvLog = new StringBuilder("Timestamp,Target,Velocity,Error,Power\n");
    private double lastFileSaveTime = 0;

    //clamping function
    public double clamp(double value, double min, double max) {
        return Math.min(Math.max(value, min), max);
    }

    //configuring motor to control
    public VelocityPID(HardwareMap hardwareMap, String motor_name, DcMotorSimple.Direction direction, double kp, double ki, double kd, double kf, double max_power, double min_power, double Voltage_compensation){
        motor = hardwareMap.get(DcMotor.class, motor_name);
        voltageSensor = hardwareMap.get(VoltageSensor.class, "Control Hub");
        this.motorName = motor_name;
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
        this.max = max_power;
        this.min = min_power;
        this.voltage_compensation = Voltage_compensation;

        //reset values
        timer.reset();
        logTimer.reset();
    }

    //sets pid target
    public void setTarget(double targetrpm) {
        this.target = targetrpm;
        this.deriv = 0;
        this.integ = 0;
        this.preverr = 0;
        this.previous = motor.getCurrentPosition();
        this.timer.reset();
    }

    //stops the pid loop
    public void stop() {
        saveLog();
        this.target = 0;
        this.deriv = 0;
        this.integ = 0;
        motor.setPower(0);
        this.timer.reset();
    }

    //actual update loop
    public void update() {
        double current = motor.getCurrentPosition();
        double deltaTime = timer.seconds();
        double getvoltage = voltageSensor.getVoltage();

        FtcDashboard dashboard = FtcDashboard.getInstance();

        if (deltaTime != 0)
            velocity = (current-previous)/deltaTime;

        double error = target - velocity;

        //I and D calculations
        integ += error*deltaTime;
        if (deltaTime != 0) {
            deriv = (error - preverr) / deltaTime;
        } else {
            deriv = 0;
        }

        //power calculation
        double power = (kp * error) + (ki * integ) + (kd * deriv) + (kf*target*voltage_compensation*getvoltage);
        motor.setPower(clamp(power, min, max));

        double currentTime = logTimer.seconds();
        csvLog.append(currentTime).append(",")
              .append(target).append(",")
              .append(velocity).append(",")
              .append(error).append(",")
              .append(motor.getPower()).append("\n");

        // Periodically save log to file every 3 seconds to prevent data loss
        if (currentTime - lastFileSaveTime > 3.0) {
            saveLog();
            lastFileSaveTime = currentTime;
        }

        //telemetry with motor-specific prefix for FTC Dashboard graphical tuning
        dashboard.getTelemetry().addData(motorName + " power", motor.getPower());
        dashboard.getTelemetry().addData(motorName + " position", current);
        dashboard.getTelemetry().addData(motorName + " target", target);
        dashboard.getTelemetry().addData(motorName + " velocity", velocity);
        dashboard.getTelemetry().addData(motorName + " error", error);
        dashboard.getTelemetry().addData(motorName + " integral", integ);
        dashboard.getTelemetry().addData(motorName + " derivative", deriv);
        dashboard.getTelemetry().addData(motorName + " feedforward", kf * target * voltage_compensation * getvoltage);
        dashboard.getTelemetry().update();

        timer.reset();
        preverr = error;
        previous = current;
    }

    public void saveLog() {
        try {
            File file = AppUtil.getInstance().getSettingsFile(motorName + "_velocity_log.csv");
            try (FileWriter writer = new FileWriter(file)) {
                writer.write(csvLog.toString());
            }
        } catch (Exception e) {
            // Ignore if file write fails
        }
    }

    public boolean withinRange(double toleranceTicks) {
        // Check if current position is within the defined tolerance range of the target
        return Math.abs(target - velocity) <= toleranceTicks;
    }

    public double velocity(){
        return velocity;
    }
}
