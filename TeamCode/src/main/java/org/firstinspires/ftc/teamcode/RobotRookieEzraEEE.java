package org.firstinspires.ftc.teamcode;


import static java.lang.Math.abs;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;


@TeleOp(group = "rookies test", name = "Ezra!!!")


public class RobotRookieEzraEEE extends LinearOpMode {


    DcMotor leftWheel;
    DcMotor rightWheel;
    CRServo Arm;
    DcMotor Intake;
    CRServo Blocker;
    DcMotorEx bigShooter;
    double forward;
    double turn;
    double Lmotor;
    double Rmotor;
    double forward2;
    double turn2;
    double Lmotor2;
    double Rmotor2;
    double shootSpeed;
    boolean pressedBumper;

    double DUNBARflowerIntakePower = 0.0;


    @Override
    public void runOpMode() throws InterruptedException {
        leftWheel = hardwareMap.get(DcMotor.class, "lwheel");
        rightWheel = hardwareMap.get(DcMotor.class, "rwheel");
        Intake = hardwareMap.get(DcMotor.class, "intake");
        Blocker = hardwareMap.get(CRServo.class, "blocker");
        bigShooter = (DcMotorEx) hardwareMap.get(DcMotor.class, "shooter");
        Arm = hardwareMap.get(CRServo.class, "arm");

        shootSpeed = 0.56;

        pressedBumper = false;


        telemetry.addLine("Joystick");
        telemetry.addLine("        Left = turn left");
        telemetry.addLine("        Right = turn right");
        telemetry.addLine("        Straight = Go forward");
        telemetry.addLine("        Backwards = Go backwards");
        telemetry.addLine("??? Move Diagonally?");
        telemetry.addLine("A = intake");
        telemetry.addLine("B = Servo (New)");
        telemetry.addLine("Bumpers = control speed of launcher");
        telemetry.addLine("Right Trigger Launcher (Toggle)");
        telemetry.addLine("Left Trigger Blocker");
        telemetry.update();

        waitForStart();

        leftWheel.setDirection(DcMotor.Direction.FORWARD);
        rightWheel.setDirection(DcMotor.Direction.REVERSE);
        Intake.setDirection(DcMotor.Direction.FORWARD);
        Blocker.setDirection(CRServo.Direction.REVERSE);
        bigShooter.setDirection(CRServo.Direction.FORWARD);


        while (opModeIsActive()) {


            forward = gamepad1.left_stick_y;
            turn = gamepad1.left_stick_x;


            Lmotor = forward + turn;
            Rmotor = forward - turn;


            leftWheel.setPower(Lmotor);
            rightWheel.setPower(Rmotor);


            forward2 = gamepad1.right_stick_y;
            turn2 = gamepad1.right_stick_x;


            Lmotor2 = forward2 + turn2;
            Rmotor2 = forward2 - turn2;


            Lmotor2 = Lmotor2 / 2;
            Rmotor2 = Rmotor2 / 2;


            if (gamepad1.left_stick_y == 0 & gamepad1.left_stick_x == 0) {
                leftWheel.setPower(Lmotor2);
                rightWheel.setPower(Rmotor2);
            }


//            if (gamepad1.b) {
//                Arm.setPower(-0.7);
//            }
//            else if (gamepad1.y) {
//                Arm.setPower(0.7);
//            }
//            else {
//                Arm.setPower(0.0);
//            }

            double DUNBARoldDFIP = DUNBARflowerIntakePower;

            if (gamepad1.b) {
                DUNBARflowerIntakePower -= 0.001;
            }
            else if (gamepad1.y) {
                DUNBARflowerIntakePower += 0.001;
            }

            DUNBARflowerIntakePower = Range.clip(DUNBARflowerIntakePower, -1.0, 1.0);
            if (DUNBARoldDFIP != DUNBARflowerIntakePower) {
                Arm.setPower(DUNBARflowerIntakePower);
            }

            if (gamepad1.a) {
                Intake.setPower(1.0);
            } else if (gamepad1.b) {
                Intake.setPower(-0.5);
            } else {
                Intake.setPower(0.0);
            }


            if (gamepad1.right_trigger_pressed) {
                bigShooter.setPower(shootSpeed);
            }
            else {
                bigShooter.setPower(0.0);
            }


            if (gamepad1.left_trigger_pressed) {
                Blocker.setDirection(CRServo.Direction.FORWARD);
                Blocker.setPower(1.0);
            }
            else {
                Blocker.setPower(0.0);
            }


            if (gamepad1.left_bumper & !pressedBumper) {
                shootSpeed = shootSpeed - 0.01;
                pressedBumper = true;
            } else if (gamepad1.right_bumper & !pressedBumper) {
                shootSpeed = shootSpeed+0.01;
                pressedBumper = true;
            } else if (!gamepad1.right_bumper & !gamepad1.left_bumper) {
                pressedBumper = false;
            }

            telemetry.addData("Consuming", gamepad1.a);
            telemetry.addData("Shooting", gamepad1.right_trigger_pressed);
            telemetry.addData("Shoot Speed", shootSpeed);
            telemetry.addData("Shooter Velocity", bigShooter.getVelocity());
            telemetry.addLine();
            telemetry.addData("Shooter RPM", "%.0f", bigShooter.getVelocity() * 60 / 28);
            telemetry.addData("DUNBARflowerIntakePower", "%.2f", DUNBARflowerIntakePower);
            telemetry.update();

        }
    }
}

