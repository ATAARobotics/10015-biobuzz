package org.firstinspires.ftc.teamcode;

import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;


// this allows a maximum amount of change per timeslice .. kind of
// like hte kooky botz "slew rate" stuff that's in solvers-lib for the
// controllers.
public class SlewMotor extends MotorEx {
    double slewRate;

    public SlewMotor(HardwareMap hw, String name, double maxRate) {
        super(hw, name);
        slewRate = maxRate;
    }

    @Override
    public void set(double power) {
        double currentPower = super.get();
        double delta = power - currentPower;
        double limited = Math.max(-slewRate, Math.min(delta, slewRate));
        super.set(currentPower += limited);
    }
}
