package org.firstinspires.ftc.teamcode.DragonsPathing.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.DragonsPathing.Drive.MecanumDrive;

@TeleOp(name = "MOTOR TUNER")
public class MotorTuner extends OpMode {
    private final double power = 0.3;
    private String teste;
    MecanumDrive drive;

    public void init() {

        drive = new MecanumDrive(hardwareMap);

        telemetry.addLine("init feito");
    }

    public void loop() {

        double x = 0;
        double y = 0;
        double turn = 0;
        teste = "PARADO";

        if (gamepad1.dpad_up) {
            x = power;
            teste = "X+";
        }
        if (gamepad1.dpad_down) {
            x = -power;
            teste = "X-";
        }
        if (gamepad1.dpad_left) {
            y = power;
            teste = "Y+";
        }
        if (gamepad1.dpad_right) {
            y = -power;
            teste = "Y-";
        }
        if (gamepad1.left_bumper) {
            turn = power;
            teste = "GIRO +";
        }
        if (gamepad1.right_bumper) {
            turn = -power;
            teste = "GIRO -";
        }

        drive.setPower(x, y, turn, 0);

        telemetry.addData("Teste:", teste);
        telemetry.addData("Potência:", power);
        telemetry.update();
    }

    public void stop() {
        drive.stop();
    }
}
