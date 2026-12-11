package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

public class Shooter {
    Servo turretServo;

    Shooter(Servo turretServo) {
        this.turretServo = turretServo;
    }

    public void aimTurret() {
        turretServo.setPosition(0.5);

    }
    public void aimTurret(double botHeading) {
        turretServo.setPosition(0.5);

    }

}

