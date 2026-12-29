/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import static java.lang.Math.abs;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.LinkedList;
import java.util.Locale;
import java.util.Queue;

/*
 * This OpMode executes a POV Game style Teleop for a direct drive robot
 * The code is structured as a LinearOpMode
 */

@TeleOp(name="Testing@Home: Teleop POV intake and shooter (m32885; linear)", group="Robot")
//@Disabled
public class RobotTeleopPOV_Linear_m32885 extends LinearOpMode {

    /* Declare OpMode members. */
    public DcMotor leftWheel = null;
    public DcMotor rightWheel = null;
    public DcMotorEx shooter = null;
    public DcMotor intake = null;
    public CRServo transfer = null;

    private final ElapsedTime runtime = new ElapsedTime();


    // REV HD Hex Motor encoder constants (No-Gearbox, 6000 RPM bare motor has 28 ticks per revolution)
    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double MAX_SHOOTER_RPM = 3000.0;

    double intakeSpeed = 0.75;
    double transferSpeed = 1.0;
    double shooterRPM = 2660;
    double shooterRuntime = 0;

    public static double NEW_P = 8.2;
    public static double NEW_I = 0.56;
    public static double NEW_D = 0.0;
    public static final double NEW_F = 0.0;

    private static class RpmSample {
        final double timestamp;
        final double rpm;

        RpmSample(double timestamp, double rpm) {
            this.timestamp = timestamp;
            this.rpm = rpm;
        }
    }


    /* -------------------------------------------------------------------------
     * GAMEPAD CONTROL MAPPINGS
     * Change button and joystick assignments here in one location.
     * ------------------------------------------------------------------------- */
    private double getDriveInput() { return -gamepad1.left_stick_y; }
    private double getTurnInput() { return -gamepad1.left_stick_x; }

    private boolean isIntakeSpeedUpPressed() { return gamepad1.dpad_up; }
    private boolean isIntakeSpeedDownPressed() { return gamepad1.dpad_down; }

    private boolean isIntakePressed() { return gamepad1.a; }
    private boolean isOuttakePressed() { return gamepad1.b; }

    private boolean isShooterTogglePressed() { return gamepad1.right_trigger > 0.05; }

    private boolean isShooterSpeedDownPressed() { return gamepad1.dpad_left; }
    private boolean isShooterSpeedUpPressed() { return gamepad1.dpad_right; }

    private boolean isTransferForwardPressed() { return gamepad1.left_trigger > 0.05; }
    private boolean isTransferReversePressed() { return gamepad1.left_bumper; }


    @Override
    public void runOpMode() {
        double left;
        double right;
        double drive;
        double turn;
        double max;

        runtime.reset();

        // Define and Initialize Motors
        leftWheel = hardwareMap.get(DcMotor.class, "lwheel");
        rightWheel = hardwareMap.get(DcMotor.class, "rwheel");
        intake = hardwareMap.get(DcMotor.class, "intake");

        // https://javadoc.io/static/org.firstinspires.ftc/RobotCore/8.1.1/com/qualcomm/robotcore/hardware/DcMotor.RunMode.html
        // https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-motor-modes/tech-tip-motor-modes.html

        // To drive forward, most robots need the motor on one side to be reversed, because the axles point in opposite directions.
        // Pushing the left stick forward MUST make robot go forward. So adjust these two lines based on your first test drive.
        // Note: The default settings assume direct drive on left and right wheels.
        leftWheel.setDirection(DcMotor.Direction.REVERSE);
        rightWheel.setDirection(DcMotor.Direction.FORWARD);

        // If there are encoders connected, switch to RUN_USING_ENCODER mode for greater accuracy
        // lwheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // rwheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        transfer = hardwareMap.get(CRServo.class, "blocker");
        transfer.setDirection(CRServo.Direction.REVERSE);

        intake.setDirection(DcMotor.Direction.FORWARD);

        shooter = (DcMotorEx) hardwareMap.get(DcMotor.class, "shooter");
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Get a reference to the motor controller and cast it as an extended functionality controller.
        // We assume it's a REV Robotics Control Hub or REV Robotics Expansion Hub, which supports the extended controller functions.
        DcMotorControllerEx motorControllerEx = (DcMotorControllerEx) shooter.getController();

        // Get the port number of our configured motor.
        int motorIndex = ((DcMotorEx) shooter).getPortNumber();

        PIDFCoefficients pidfNew = new PIDFCoefficients(NEW_P, NEW_I, NEW_D, NEW_F);
        motorControllerEx.setPIDFCoefficients(motorIndex, DcMotor.RunMode.RUN_USING_ENCODER, pidfNew);

        // Send telemetry message to signify robot waiting;
        telemetry.addData(">", "Robot Ready.  Press START.");    //
        telemetry.update();

        // Wait for the game to start (driver presses START)
        waitForStart();

        Queue<RpmSample> rpmSamples = new LinkedList<>();
        String timeAtSuccess = "";

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {

            // Run wheels in POV mode (note: The joystick goes negative when pushed forward, so negate it)
            // In this mode the Left stick moves the robot fwd and back, the Right stick turns left and right.
            // This way it's also easy to just drive straight, or just turn.
            drive = getDriveInput();
            turn = getTurnInput();

            // Combine drive and turn for blended motion.
            // TODO adjust /= 2 for competition and advanced training
            left = drive + turn;
            left /= 2;
            right = drive - turn;
            right /= 2;

            // Normalize the values so neither exceed +/- 1.0
            max = Math.max(Math.abs(left), Math.abs(right));
            if (max > 1.0) {
                left /= max;
                right /= max;
            }

            // Output the safe vales to the motor drives.
            leftWheel.setPower(left);
            rightWheel.setPower(right);

            // change the intake speed for testing purposes
            if (isIntakeSpeedUpPressed())
                intakeSpeed += 0.02;
            else if (isIntakeSpeedDownPressed())
                intakeSpeed -= 0.02;

            // limit intake_speed value to a valid value;
            intakeSpeed = Range.clip(intakeSpeed, 0, 0.9);

            // Activate intake or outtake, if desired
            if (isIntakePressed())
                // intake
                intake.setPower(intakeSpeed);
            else if (isOuttakePressed())
                // outtake
                intake.setPower(-intakeSpeed / 1.5);
            else
                intake.setPower(0.0);


            // Turn shooter on or off
            if (isShooterTogglePressed() && shooterRuntime < -4) {
                if (shooter.getPower() > 0.0) {
                    shooter.setVelocity(0);
                }
                else {
                    shooter.setVelocity(shooterRPM * SHOOTER_TICKS_PER_REV / 60.0);
                }
                shooterRuntime = 0;
                runtime.reset();
            }

            shooterRuntime -= 1;

            if (shooterRuntime < -600) {
                shooter.setVelocity(0);
            }


            // Use dpad left & right to adjust the shooter speed
            if (isShooterSpeedDownPressed() || isShooterSpeedUpPressed()) {
                if (isShooterSpeedDownPressed()) {
                    shooterRPM -= 20;
                } else if (isShooterSpeedUpPressed()) {
                    shooterRPM += 20;
                }

                shooterRPM = Range.clip(shooterRPM, 0, MAX_SHOOTER_RPM);
                if (shooter.getPower() > 0.0) {
                    shooter.setVelocity(shooterRPM * SHOOTER_TICKS_PER_REV / 60.0);
                }
            }

            if (isTransferForwardPressed()) {
                transfer.setDirection(CRServo.Direction.FORWARD);
                transfer.setPower(transferSpeed);
            }
            else if (isTransferReversePressed())
            {
                transfer.setDirection(CRServo.Direction.REVERSE);
                transfer.setPower(transferSpeed);
            }
            else
                transfer.setPower(0);

            // Calculate actual RPM from DcMotorEx getVelocity() (returns ticks/sec)
            double actualRPM = shooter.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;

            double currentTime = runtime.seconds();
            rpmSamples.add(new RpmSample(currentTime, actualRPM));
            RpmSample head = rpmSamples.peek();
            while (head != null && (currentTime - head.timestamp) > 0.2) {
                rpmSamples.poll();
                head = rpmSamples.peek();
            }

            double sumRPM = 0;
            boolean allWithin25 = !rpmSamples.isEmpty();
            for (RpmSample sample : rpmSamples) {
                sumRPM += sample.rpm;
                if (abs(sample.rpm - shooterRPM) > 40) {
                    allWithin25 = false;
                }
            }
            double movingAverageRPM = rpmSamples.isEmpty() ? actualRPM : (sumRPM / rpmSamples.size());

            if (shooter.getPower() > 0.0 && abs(movingAverageRPM - shooterRPM) <= 40.0 && allWithin25 && timeAtSuccess.isEmpty()) {
                timeAtSuccess = String.format(Locale.US, "%.2f s", currentTime);
            }


            // Send telemetry message to signify robot running;
            telemetry.addData("intake",  "Speed = %.2f", intakeSpeed);
            telemetry.addData("left",  "%.2f", left);
            telemetry.addData("right", "%.2f", right);
            telemetry.addData("feeder (blocker)", "%.2f", transferSpeed);
            telemetry.addLine("Shooter:");
            telemetry.addData("            shooterRPM (goal)", "%.0f RPM", shooterRPM);
            telemetry.addData("           actualRPM (actual)", "%.0f RPM", actualRPM);
            telemetry.addData("        shooter.getVelocity()", "%.1f ticks/s", shooter.getVelocity());
            telemetry.addData("           shooter.getPower()", "%.2f", shooter.getPower());
            telemetry.addData(" shooter.getCurrentPosition()", "%d", shooter.getCurrentPosition());
            telemetry.addData("       shooter_RPM_moving_avg", "%.0f RPM", movingAverageRPM);
            telemetry.addData("                  time to RPM", timeAtSuccess);
            telemetry.addLine();
            telemetry.addData("P,I,D,F      (RAW) : ", "%.04f, %.04f, %.04f, %.04f",
                    NEW_P, NEW_I, NEW_D, NEW_F);
            telemetry.addData("Runtime (sec)", "%.01f", runtime.seconds());


            telemetry.update();

            // TODO change to Iterative (SDK-based) approach--no blocking of threads using sleep!!!
             sleep(50);
        }
    }
}
