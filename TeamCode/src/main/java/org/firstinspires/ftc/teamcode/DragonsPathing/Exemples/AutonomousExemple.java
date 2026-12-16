package org.firstinspires.ftc.teamcode.DragonsPathing.Exemples;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Follower;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.HeadingMode;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Path;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.PathType;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Point;

public class AutonomousExemple extends OpMode {
    private int caso;
    ElapsedTime time;
    Follower follower;
    Point p0;
    Point p1, p2, p3, p4, p5;
    Path path1, path2, path3, path4, path5;
    DcMotorEx intake;

    public void init() {

        p0 = new Point(0, 0,  0);

        p1 = new Point(50, 10, 0);
        p2 = new Point(30, 45, 90);
        p3 = new Point(50, 50, 0);
        p4 = new Point(90, 90, 180);
        p5 = new Point(10, 50, 0);

        path1 = new Path(PathType.P2P, HeadingMode.CONSTANT, p0, p1);
        path2 = new Path(PathType.P2P, HeadingMode.LINEAR, p1, p2);
        path3 = new Path(PathType.P2P, HeadingMode.TANGENTIAL, p2, p3);
        path4 = new Path(PathType.P2P, HeadingMode.CONSTANT, p3, p4);
        path5 = new Path(PathType.P2P, HeadingMode.LINEAR, p4, p5);

        intake = hardwareMap.get(DcMotorEx.class, "intake");

        time = new ElapsedTime();

        follower = new Follower(hardwareMap, p0.getX(), p0.getY(), p0.getHeading());

        telemetry.addLine("init feito");
    }

    public void start() {
        resetRuntime();
        caso = 1;
        time.reset();
        time.startTime();
    }

    public void loop() {

        follower.update();

        //A criação de Autônomos funciona por casos com blocos de ações.
        //Cada bloco pode executar um movimento do chassi ou acionar um subsistema do robô, como o intake

        if (caso == 1) {

            //No início do autônomo, começamos a seguir o path1
            follower.followPath(path1, telemetry);

            //Quando o robô alcançar metade do caminho, o intake começará a girar.
            //Esse motor é apenas um exemplo, não necessáriamente o seu possui esse nome.
            if(follower.t >= 0.5){
                intake.setPower(1);
            }
            //Ao fim do path, passamos para o próximo caso e realizamos as ações que queremos ao fim do caminho,
            //como parar o intake:
            if (!follower.followerIsBusy()) {
                intake.setPower(0);
                time.reset();
                caso = 1;
            }
        }


        //Os casos não precisam necessáriamente representar movimentos ou ações, podemos apenas fazer o robô esperar:
        if(caso == 2){
            //Nesse caso, o robô fica parado por um segundo. Depois, continua seguindo o pathing normalmente.
            if(time.milliseconds() > 1000){
                caso = 3;
            }
        }

        if(caso == 3){
            follower.followPath(path2, telemetry);
            if(!follower.followerIsBusy()){
                //É importante tomar cuidado se está ou não reiniciando o tempo ao fim do Path
                //caso o próximo caso utilize ele.
                time.reset();
                caso = 4;
            }
        }

        if(caso == 4){
            //Neste caso, o robô começa a girar o intake e para após 1,5 segundos
            intake.setPower(1);
            if(time.milliseconds() > 1500){
                intake.setPower(0);
                caso = 5;
            }
        }

        if(caso == 5){
            follower.followPath(path3, telemetry);
            if(!follower.followerIsBusy()){
                caso = 6;
            }
        }

        if(caso == 6){
            follower.followPath(path4, telemetry);
            if(!follower.followerIsBusy()){
                caso = 7;
            }
        }

        if(caso == 7){
            follower.followPath(path5, telemetry);
            if(!follower.followerIsBusy()){
                caso = 8;
            }
        }

        telemetry.addData("Tempo", time);
        telemetry.addData("Caso:", caso);
        telemetry.update();
    }

    public void stop() {
    }
}