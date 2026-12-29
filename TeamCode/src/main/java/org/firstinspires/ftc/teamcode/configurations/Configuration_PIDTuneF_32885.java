// Source: https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pidf_coefficients/pidf-coefficients.html#changing-pidf-coefficients

package org.firstinspires.ftc.teamcode.configurations;

import static java.lang.Math.abs;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.LinkedList;
import java.util.Locale;
import java.util.Queue;

/**
 * Created by Tom on 9/26/17.  Updated 9/24/2021 for PIDF.
 * Updated 12/24/2026 & 12/28/2026 for 32885.
 * This assumes that you are using a REV Robotics Control Hub or REV Robotics Expansion Hub
 * as your DC motor controller.  This OpMode uses the extended/enhanced
 * PIDF-related functions of the DcMotorControllerEx class.
 */

@Autonomous(name="Concept: Tune F Controller", group = "Concept")
public class Configuration_PIDTuneF_32885 extends LinearOpMode {

    // our DC motor
    DcMotor motorShooter;
    DcMotorEx shooter = null;

    private final ElapsedTime runtime = new ElapsedTime();

    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double MAX_SHOOTER_RPM = 3000.0;

    double shooterRPM = 2440;
    double shooter_runtime = 0;


    public static double NEW_P = 1.3;
    public static double NEW_I = 0;
    public static double NEW_D = 0;
    public static double NEW_F = 13.43; // 2440 vMax translates to 5229 RPM

    private static class RpmSample {
        final double timestamp;
        final double rpm;

        RpmSample(double timestamp, double rpm) {
            this.timestamp = timestamp;
            this.rpm = rpm;
        }
    }

    // These values are for illustration only; they must be set
    // and adjusted for each motor based on its planned usage.

    private boolean forcePIDToUpdate() { return gamepad1.x; }
    private boolean isPDownPressed() { return gamepad1.left_stick_y < -0.1; }
    private boolean isPUpPressed() { return gamepad1.left_stick_y > +0.1; }

    private boolean isIUpPressed() { return gamepad1.dpad_up; }
    private boolean isIDownPressed() { return gamepad1.dpad_down; }

    private boolean isDUpPressed() { return gamepad1.a; }
    private boolean isDDownPressed() { return gamepad1.b; }
    private double getFPressed() { return gamepad1.right_stick_y; }

    private boolean isShooterTogglePressed() { return gamepad1.right_trigger > 0.05; }

    private boolean isShooterSpeedDownPressed() { return gamepad1.dpad_left; }
    private boolean isShooterSpeedUpPressed() { return gamepad1.dpad_right; }

    private boolean isTransferForwardPressed() { return gamepad1.left_trigger > 0.05; }
    private boolean isTransferReversePressed() { return gamepad1.left_bumper; }

    public void runOpMode() {
        // get reference to DC motor.

        shooter = (DcMotorEx) hardwareMap.get(DcMotor.class, "shooter");
        shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        motorShooter = hardwareMap.get(DcMotor.class, "shooter");


        telemetry.addData(">", "P (Proportional): Main control gain; higher P = faster response but can cause oscillation.");
        telemetry.addData(">", "I (Integral): Eliminates steady-state error; can cause windup if not limited.");
        telemetry.addData(">", "D (Derivative): Dampens oscillations; adds resistance to motion.");
        telemetry.addData(">", "F (Feedforward): Optional; compensates for known load or speed requirements.");
        telemetry.update();

        // wait for start command.
        waitForStart();

        boolean isPIDReady = true;

        // Get a reference to the motor controller and cast it as an extended functionality controller.
        // We assume it's a REV Robotics Control Hub or REV Robotics Expansion Hub, which supports the extended controller functions.
        DcMotorControllerEx motorControllerEx = (DcMotorControllerEx) motorShooter.getController();

        // Get the port number of our configured motor.
        int motorIndex = ((DcMotorEx) motorShooter).getPortNumber();

        // Get the PIDF coefficients for the RUN_USING_ENCODER RunMode.
        PIDFCoefficients pidfOrig = motorControllerEx.getPIDFCoefficients(motorIndex, DcMotor.RunMode.RUN_USING_ENCODER);

        // Re-read coefficients and verify change.
        PIDFCoefficients pidfModified = motorControllerEx.getPIDFCoefficients(motorIndex, DcMotor.RunMode.RUN_USING_ENCODER);

        Queue<RpmSample> rpmSamples = new LinkedList<>();
        String timeAtSuccess = "";
        // Display info to user.
        while(opModeIsActive()) {

            // Turn shooter on or off
            if (isShooterTogglePressed() && runtime.seconds() > 1.0) {
                if (shooter.getPower() > 0.0) {
                    shooter.setVelocity(0);
                }
                else {
                    shooter.setVelocity(shooterRPM * SHOOTER_TICKS_PER_REV / 60.0);
                }
                runtime.reset();
                rpmSamples.clear();
                timeAtSuccess = "";
            }


            // Use dpad left & right to adjust the shooter speed
            if (isShooterSpeedDownPressed() || isShooterSpeedUpPressed()) {
                if (isShooterSpeedDownPressed()) {
                    shooterRPM -= 1;
                } else if (isShooterSpeedUpPressed()) {
                    shooterRPM += 1;
                }

                shooterRPM = Range.clip(shooterRPM, 0, MAX_SHOOTER_RPM);
                if (shooter.getPower() > 0.0) {
                    shooter.setVelocity(shooterRPM * SHOOTER_TICKS_PER_REV / 60.0);
                }
            }

            if (isPDownPressed() || isPUpPressed()) {
                if (isPDownPressed()) NEW_P -= 0.01;
                else if (isPUpPressed()) NEW_P += 0.01;

                NEW_P = Range.clip(NEW_P, 0, 20);
                isPIDReady = true;
            }

            if (isIDownPressed() || isIUpPressed()) {
                if (isIDownPressed()) NEW_I -= 0.001;
                else if (isIUpPressed()) NEW_I += 0.001;

                NEW_I = Range.clip(NEW_I, 0, 10);
                isPIDReady = true;
            }

            if (isDDownPressed() || isDUpPressed()) {
                if (isDDownPressed()) NEW_D -= 0.001;
                else if (isDUpPressed()) NEW_D += 0.001;

                NEW_D = Range.clip(NEW_D, 0, 10);
                isPIDReady = true;
            }

            double fValue = getFPressed();
            if (abs(fValue) > 0.1) {NEW_F += fValue / 10;}
            NEW_F = Range.clip(NEW_F, 0, 50);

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

            telemetry.addData("Runtime (sec)", "%.01f", runtime.seconds());
            telemetry.addData("P,I,D,F      (RAW) : ", "%.04f, %.04f, %.04f, %.04f",
                    NEW_P, NEW_I, NEW_D, NEW_F);
            telemetry.addData("P,I,D,F     (orig) : ", "%.04f, %.04f, %.04f, %.04f",
                    pidfOrig.p, pidfOrig.i, pidfOrig.d, pidfOrig.f);
            telemetry.addData("P,I,D,F (modified) : ", "%.04f, %.04f, %.04f, %.04f",
                    pidfModified.p, pidfModified.i, pidfModified.d, pidfModified.f);

            telemetry.addData("shooter_RPM_setting", "%.0f RPM", shooterRPM);
            telemetry.addData("shooter_RPM_actual", "%.0f RPM", actualRPM);
            telemetry.addData("shooter_RPM_moving_avg", "%.0f RPM", movingAverageRPM);
            telemetry.addData("time to RPM", timeAtSuccess);
            telemetry.addData("shooter.getVelocity()", "%.1f ticks/s", shooter.getVelocity());
            telemetry.addData("shooter.getPower()", "%.2f", shooter.getPower());
            telemetry.addData("shooter.getCurrentPosition()", "%d", shooter.getCurrentPosition());

            telemetry.update();

            if (forcePIDToUpdate()) {
                // change coefficients
                PIDFCoefficients pidfNew = new PIDFCoefficients(NEW_P, NEW_I, NEW_D, NEW_F);
                motorControllerEx.setPIDFCoefficients(motorIndex, DcMotor.RunMode.RUN_USING_ENCODER, pidfNew);

                // Re-read coefficients and verify change.
                pidfModified = motorControllerEx.getPIDFCoefficients(motorIndex, DcMotor.RunMode.RUN_USING_ENCODER);
            }
        }
    }
}
