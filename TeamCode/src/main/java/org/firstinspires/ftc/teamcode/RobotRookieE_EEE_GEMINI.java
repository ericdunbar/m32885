package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(group = "rookies test", name = "Ezra!!!")
@Disabled
public class RobotRookieE_EEE_GEMINI extends LinearOpMode {

    DcMotor leftWheel;
    DcMotor rightWheel;
    CRServo arm;
    DcMotorEx intake;
    CRServo blocker;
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

    @Override
    public void runOpMode() {
        leftWheel = hardwareMap.get(DcMotor.class, "lwheel");
        rightWheel = hardwareMap.get(DcMotor.class, "rwheel");
        intake = (DcMotorEx) hardwareMap.get(DcMotor.class, "intake");
        blocker = hardwareMap.get(CRServo.class, "blocker");
        bigShooter = (DcMotorEx) hardwareMap.get(DcMotor.class, "shooter");
        arm = hardwareMap.get(CRServo.class, "arm");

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
        intake.setDirection(DcMotor.Direction.FORWARD);
        blocker.setDirection(CRServo.Direction.REVERSE);
        bigShooter.setDirection(DcMotor.Direction.FORWARD);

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

            if (gamepad1.left_stick_y == 0 && gamepad1.left_stick_x == 0) {
                leftWheel.setPower(Lmotor2);
                rightWheel.setPower(Rmotor2);
            }

            if (gamepad1.b) {
                arm.setPower(-0.5);
            } else if (gamepad1.y) {
                arm.setPower(0.5);
            } else {
                arm.setPower(0.0);
            }

            if (gamepad1.a) {
                intake.setPower(1.0);
            } else {
                intake.setPower(0.0);
            }

            if (gamepad1.right_trigger_pressed) {
                bigShooter.setPower(shootSpeed);
            } else {
                bigShooter.setPower(0.0);
            }

            if (gamepad1.left_trigger_pressed) {
                blocker.setDirection(CRServo.Direction.FORWARD);
                blocker.setPower(1.0);
            } else {
                blocker.setPower(0.0);
            }

            if (gamepad1.left_bumper && !pressedBumper) {
                shootSpeed -= 0.01;
                pressedBumper = true;
            } else if (gamepad1.right_bumper && !pressedBumper) {
                shootSpeed += 0.01;
                pressedBumper = true;
            } else if (!gamepad1.right_bumper && !gamepad1.left_bumper) {
                pressedBumper = false;
            }

            telemetry.addData("Consuming", gamepad1.a);
            telemetry.addData("Shooting", gamepad1.right_trigger_pressed);
            telemetry.addData("Shoot Speed", shootSpeed);
            telemetry.addData("Shooter Velocity", bigShooter.getVelocity());
            telemetry.addLine();
            telemetry.addData("Shooter RPM", "%.0f", bigShooter.getVelocity() * 60 / 28);
            telemetry.update();
        }
    }
}
