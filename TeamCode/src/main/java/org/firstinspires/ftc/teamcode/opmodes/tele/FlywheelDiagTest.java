package org.firstinspires.ftc.teamcode.opmodes.tele;

import android.util.Log;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import java.util.Locale;
import java.util.UUID;

/** Isolated flywheel diagnostic. No transfer or blocker commands. */
@TeleOp(name="Flywheel Diagnostic Test", group="Test")
public final class FlywheelDiagTest extends OpMode {
    private enum Mode { ENCODER_ONLY, OPEN_LOOP, VELOCITY }
    private Mode mode = Mode.ENCODER_ONLY;
    private DcMotorEx motor;
    private final ElapsedTime clock = new ElapsedTime();
    private final String session = UUID.randomUUID().toString();
    private static final double CPR = 28.0; // Verify actual motor encoder specification.
    private static final double RATIO = 47/30.0; // Flywheel RPM / motor RPM; verify mechanically.
    private static final double MAX_SECONDS = 5.0;
    private static final double MAX_SPEED = 1500.0;
    private static final double MIN_VOLTAGE = 10.5;
    private double power = 0.10, target = 300.0;
    private double startTime, lastLog, previousTime, lastMotionTime;
    private int zeroPosition, previousPosition, lastPosition, trial;
    private double positionVelocity = Double.NaN;
    private boolean running;
    private String status = "Encoder only";

    @Override public void init() {
        motor = hardwareMap.get(DcMotorEx.class, "flywheel");
        motor.setPower(0);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setVelocityPIDFCoefficients(10, 3, 0, 11.7);
        zeroPosition = previousPosition = lastPosition = motor.getCurrentPosition();
        previousTime = lastMotionTime = clock.seconds();
        Log.i("FW_DIAG", "session,trial,time_s,mode,direction,running,power_setting,target_setting,position,delta_ticks,velocity,position_velocity,motor_rpm,estimated_wheel_rpm,current_A,voltage,run_mode,status");
        telemetry.addLine("Remove all pollens. Keep mechanism guarded. No transfer commands.");
        telemetry.update();
    }

    private double voltage() {
        double v = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double x = s.getVoltage();
            if (Double.isFinite(x) && x > 0) v = Math.min(v, x);
        }
        return Double.isFinite(v) ? v : Double.NaN;
    }

    private void halt(String reason) {
        running = false;
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
        status = reason;
    }

    @Override public void loop() {
        try { updateTest(); }
        catch (RuntimeException e) {
            halt("Exception: " + e.getClass().getSimpleName());
            throw e;
        }
    }

    private void updateTest() {
        double now = clock.seconds();
        int pos = motor.getCurrentPosition();
        double v = motor.getVelocity(), battery = voltage();
        if (pos != lastPosition || !Double.isFinite(v) || Math.abs(v) > 5) lastMotionTime = now;
        lastPosition = pos;
        if (now - previousTime >= 0.25) {
            positionVelocity = ((long)pos - previousPosition) / (now - previousTime);
            previousPosition = pos;
            previousTime = now;
        }
        boolean stationary = now - lastMotionTime >= 0.5;
        boolean enable = gamepad1.right_trigger > 0.7;
        boolean startPressed = gamepad1.aWasPressed();
        if (gamepad1.b) halt("Operator stop");
        else if (running) {
            if (!enable) halt("Trigger released");
            else if (now - startTime >= MAX_SECONDS) halt("Trial complete");
            else if (!Double.isFinite(v) || Math.abs(v) > MAX_SPEED) halt("Velocity safety limit");
            else if (!Double.isFinite(battery) || battery < MIN_VOLTAGE) halt("Voltage safety limit");
        } else if (stationary) {
            if (gamepad1.xWasPressed()) {
                mode = Mode.values()[(mode.ordinal()+1)%Mode.values().length];
                status = "Selected " + mode;
            }
            if (gamepad1.yWasPressed() && !enable) {
                motor.setDirection(motor.getDirection() == DcMotorSimple.Direction.FORWARD ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                zeroPosition = previousPosition = lastPosition = motor.getCurrentPosition();
                previousTime = now;
                positionVelocity = Double.NaN;
                status = "Direction changed; verify physical clearance";
            }
            if (gamepad1.leftBumperWasPressed()) {
                zeroPosition = previousPosition = lastPosition = motor.getCurrentPosition();
                previousTime = now;
                positionVelocity = Double.NaN;
            }
            if (gamepad1.dpadUpWasPressed()) {
                if (mode == Mode.OPEN_LOOP) power = Math.min(0.5, power+0.05);
                if (mode == Mode.VELOCITY) target = Math.min(1250, target+50);
            }
            if (gamepad1.dpadDownWasPressed()) {
                if (mode == Mode.OPEN_LOOP) power = Math.max(0.05, power-0.05);
                if (mode == Mode.VELOCITY) target = Math.max(100, target-50);
            }
            if (startPressed && enable && mode != Mode.ENCODER_ONLY && Double.isFinite(battery) && battery >= MIN_VOLTAGE && Double.isFinite(v)) {
                trial++;
                startTime = now;
                running = true;
                status = "Running";
                if (mode == Mode.OPEN_LOOP) {
                    motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    motor.setPower(power);
                } else {
                    motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    motor.setVelocityPIDFCoefficients(10, 3, 0, 11.7);
                    motor.setVelocity(target);
                }
            }
        }
        if (startPressed && !running && !gamepad1.b) {
            if (mode == Mode.ENCODER_ONLY) status = "Start rejected: select powered mode";
            else if (!enable) status = "Start rejected: hold RT fully first";
            else if (!Double.isFinite(v)) status = "Start rejected: invalid encoder velocity";
            else if (!Double.isFinite(battery) || battery < MIN_VOLTAGE) status = "Start rejected: battery voltage";
            else if (!stationary) status = "Start rejected: encoder not stationary";
        }
        double current = motor.getCurrent(CurrentUnit.AMPS);
        double rpm = v*60/CPR;
        PIDFCoefficients pidf = motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        telemetry.addData("RT / enabled / stationary", "%.2f / %b / %b", gamepad1.right_trigger, enable, stationary);
        telemetry.addData("Stationary time (s)", "%.2f", now-lastMotionTime);
        telemetry.addData("Running / trial", "%b / %d", running, trial);
        telemetry.addData("Mode / status", "%s / %s", mode, status);
        telemetry.addData("Direction / actual run mode", "%s / %s", motor.getDirection(), motor.getMode());
        telemetry.addData("Power setting / velocity setting", "%.2f / %.0f", power,target);
        telemetry.addData("Encoder position / delta", "%d / %d",pos,(long)pos-zeroPosition);
        telemetry.addData("Hub velocity / position-derived ticks/s", "%.1f / %.1f",v,positionVelocity);
        telemetry.addData("Motor RPM / estimated wheel RPM", "%.0f / %.0f",rpm,rpm*RATIO);
        telemetry.addData("Configured CPR / assumed CPR", "%.2f / %.2f",motor.getMotorType().getTicksPerRev(),CPR);
        telemetry.addData("Current A / battery V", "%.2f / %.2f",current,battery);
        telemetry.addData("PIDF", "%.2f %.2f %.2f %.2f",pidf.p,pidf.i,pidf.d,pidf.f);
        telemetry.addLine("X mode | Y direction (RT released) | LB zero count");
        telemetry.addLine("Dpad up/down setting | Hold RT + A run | B or release RT stop");
        telemetry.addLine("Wait for physical stop before changing settings or touching mechanism.");
        telemetry.update();
        if (now-lastLog >= 0.05) {
            lastLog=now;
            Log.i("FW_DIAG",String.format(Locale.US,"%s,%d,%.3f,%s,%s,%b,%.3f,%.1f,%d,%d,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%s,%s",session,trial,now,mode,motor.getDirection(),running,power,target,pos,(long)pos-zeroPosition,v,positionVelocity,rpm,rpm*RATIO,current,battery,motor.getMode(),status));
        }
    }

    @Override public void stop() { if (motor != null) halt("OpMode stopped"); }
}
