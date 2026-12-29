package org.firstinspires.ftc.teamcode.opmodes.tele;

import android.util.Log;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import java.util.Locale;
import java.util.UUID;

/** Fixed-location four-pollen test. No accuracy entry or automatic re-feed. */
@TeleOp(name="Simple Continuous Shooting Test PIDF Tuning", group="Test")
public final class ContinuousShootingPIDFSimple extends OpMode {
    // Provisional limits from the previously tested range. Verify before increasing.
    private static final double MIN_TARGET=500, MAX_TARGET=1200, MAX_MEASURED=1500;
    private static final double TOLERANCE=25, MIN_VOLTAGE=10.5;
    private static final double READY_TIMEOUT=5, FEED_TIMEOUT=6;
    private static final double[] INITIAL={5,0,0,11.7}, STEP={.5,.1,.05,.05}, MAX={15,3,1,16};
    private static final String[] NAMES={"P","I","D","F"};
    private final double[] gains=INITIAL.clone();
    private final Flywheel wheel=Flywheel.INSTANCE;
    private final Transfer transfer=Transfer.INSTANCE;
    private final Blocker blocker=Blocker.INSTANCE;
    private DcMotorEx motor;
    private PIDFCoefficients original;
    private enum State { STOPPED, SPINNING, FEEDING }
    private State state=State.STOPPED;
    private double target=1000, start, feedStart, nextSample;
    private double readyTime=Double.NaN, feedTime=Double.NaN, totalTime=Double.NaN;
    private double peak=Double.NaN, before=Double.NaN, minimum=Double.NaN;
    private double feedSum;
    private int selected, run, feedCount;
    private String status="Stopped";
    private final String session=UUID.randomUUID().toString();
    private double now(){return System.nanoTime()/1e9;}
    private double voltage(){double v=Double.POSITIVE_INFINITY; for(VoltageSensor s:hardwareMap.voltageSensor){double x=s.getVoltage();if(Double.isFinite(x)&&x>0)v=Math.min(v,x);}return Double.isFinite(v)?v:Double.NaN;}
    @Override public void init(){
        motor=hardwareMap.get(DcMotorEx.class,"flywheel");
        original=motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        wheel.init(motor); wheel.stop();
        transfer.init(hardwareMap.get(DcMotorEx.class,"transfer1"),hardwareMap.get(DcMotorEx.class,"transfer2"));
        blocker.init(hardwareMap.get(Servo.class,"blocker"));
        transfer.stop(); blocker.close();
    }
    private void log(String event,double t,double v,double volts){
        Log.i("FW_CONT_PIDF",String.format(Locale.US,
                "FWC,%s,%d,%.3f,%s,%.4f,%.4f,%.4f,%.4f,%.1f,%.3f,%.3f,%.3f,%s",
                session,run,(t-start)*1000,state,gains[0],gains[1],gains[2],gains[3],target,v,volts,motor.getCurrent(CurrentUnit.AMPS),event));
    }
    private void finish(String reason,boolean complete,double t,double v,double volts){
        boolean active=state!=State.STOPPED;
        if(active){totalTime=t-start;if(state==State.FEEDING)feedTime=t-feedStart;}
        transfer.stop(); wheel.stop(); blocker.close();
        if(active){log(complete?"COMPLETE":"ABORT",t,v,volts);Log.i("FW_CONT_PIDF","FWE,"+session+","+run+","+reason);}
        state=State.STOPPED; status=reason;
    }
    @Override public void loop(){
        double t=now(), v=wheel.getVelocity(), volts=voltage();
        boolean unsafe=!Double.isFinite(v)||!Double.isFinite(volts)||volts<MIN_VOLTAGE||v < -50||Math.abs(v)>MAX_MEASURED;
        if(gamepad1.b){finish("Operator stop",false,t,v,volts);}
        else if(state!=State.STOPPED && unsafe){finish("Safety abort",false,t,v,volts);}
        else if(state==State.STOPPED){
            if(gamepad1.leftStickButtonWasPressed())selected=(selected+1)%4;
            if(gamepad1.dpadLeftWasPressed())gains[selected]=Math.max(0,gains[selected]-STEP[selected]);
            if(gamepad1.dpadRightWasPressed())gains[selected]=Math.min(MAX[selected],gains[selected]+STEP[selected]);
            if(gamepad1.dpadUpWasPressed())target=Math.min(MAX_TARGET,target+5);
            if(gamepad1.dpadDownWasPressed())target=Math.max(MIN_TARGET,target-5);
            if(gamepad1.xWasPressed())System.arraycopy(INITIAL,0,gains,0,4);
            if(gamepad1.aWasPressed()){
                if(unsafe||Math.abs(v)>5){status="Start rejected: voltage/speed or wheel moving";}
                else {
                    wheel.setCoefficients(new PIDFCoefficients(gains[0],gains[1],gains[2],gains[3]));
                    PIDFCoefficients c=wheel.getCoefficients();gains[0]=c.p;gains[1]=c.i;gains[2]=c.d;gains[3]=c.f;
                    run++;readyTime=feedTime=totalTime=before=minimum=Double.NaN;peak=v;feedSum=0;feedCount=0;
                    start=now();state=State.SPINNING;wheel.setVelocity(target);nextSample=start;
                    log("TARGET_SET",start,v,volts);status="Spinning up";
                }
            }
        } else if(state==State.SPINNING){
            peak=Math.max(peak,v);
            if(t-start>=READY_TIMEOUT)finish("Spin-up timeout",false,t,v,volts);
            else if(v>=target-TOLERANCE){
                readyTime=t-start;before=minimum=v;log("VELOCITY_READY",t,v,volts);
                blocker.open();transfer.setPower(1.0);feedStart=now();state=State.FEEDING;
                log("TRANSFER_START",feedStart,v,volts);status="Feeding: Y after fourth pollen";
            }
        } else if(state==State.FEEDING){
            minimum=Math.min(minimum,v);
            if(gamepad1.yWasPressed())finish("Operator ended volley",true,t,v,volts);
            else if(t-feedStart>=FEED_TIMEOUT)finish("Feed timeout",false,t,v,volts);
        }
        if(state!=State.STOPPED && t>=nextSample){
            if(state==State.FEEDING){feedSum+=v;feedCount++;}
            log("SAMPLE",now(),v,volts);nextSample=now()+.02;
        }
        telemetry.addData("State",state);telemetry.addData("Status",status);telemetry.addData("Run",run);
        telemetry.addData("PIDF","%.3f / %.3f / %.3f / %.3f",gains[0],gains[1],gains[2],gains[3]);
        telemetry.addData("Selected",NAMES[selected]);telemetry.addData("Target / actual","%.0f / %.1f",target,v);
        telemetry.addData("Estimated flywheel RPM","%.0f",wheel.getFlywheelRPM());
        telemetry.addData("Ready time / feed time / total (s)","%.3f / %.3f / %.3f",readyTime,state==State.FEEDING?t-feedStart:feedTime,totalTime);
        telemetry.addData("Spin peak / before feed / minimum","%.1f / %.1f / %.1f",peak,before,minimum);
        telemetry.addData("Mean feed velocity",feedCount==0?Double.NaN:feedSum/feedCount);
        telemetry.addData("Voltage / current","%.2f V / %.2f A",volts,motor.getCurrent(CurrentUnit.AMPS));
        telemetry.addLine("A start | Y finish | B stop | X reset gains (stopped)");
        telemetry.addLine("Stopped: L3 select PIDF; left/right adjust; up/down velocity");telemetry.update();
    }
    @Override public void stop(){
        try{finish("OpMode stopped",false,now(),wheel.getVelocity(),voltage());}
        finally{if(original!=null)wheel.setCoefficients(original);}
    }
}
