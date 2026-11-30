package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * CRASH 6837 — Base Bot drive (split arcade + IMU heading hold). No sensors needed.
 *
 * Gamepad1:
 *   left stick up/down  = forward / back
 *   right stick left/right = steer
 *   right bumper (hold) = slow mode for lining up
 *   BACK = re-zero heading
 *   Y    = turn heading hold on/off (in case it misbehaves during testing)
 *
 * Heading hold: when the steer stick is centered and you're driving, the IMU keeps the
 * robot pointed straight. If no IMU is found in the config, it just drives without it.
 *
 * FIRST-RUN CHECKLIST (robot on blocks, wheels off the ground):
 *   1. Push left stick up. Both wheels should spin "forward." If one spins backward,
 *      move the REVERSE line to the other motor.
 *   2. Push right stick right. Robot should turn right (left wheel forward, right back).
 *      If it's backwards, set STEER_SIGN = -1.
 *   3. Turn the robot left by hand and watch telemetry "Heading": it should go UP.
 *      If it changes very little or goes the wrong way, LOGO/USB below are wrong.
 */
@Utility(name = "IMU test", description = "Tests driving with the built in IMU")
public class BaseBotDrive extends LinearOpMode {

    // ---- Set these to match how the Control Hub is mounted on the robot ----
    // LOGO = which way the REV logo on the hub faces. USB = which way the USB ports face.
    private static final RevHubOrientationOnRobot.LogoFacingDirection LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // ---- Driving feel ----
    private static final double STEER_SIGN = 1.0;      // flip to -1 if steering is backwards
    private static final double MAX_POWER = 1.0;       // lower (e.g. 0.6) for first tests
    private static final double SLOW_MODE = 0.35;      // power multiplier while holding RB
    private static final double STICK_DEADBAND = 0.05;

    // ---- Heading hold tuning ----
    private static final double KP_HOLD = 0.02;         // too wiggly -> lower; still drifts -> raise
    private static final double HOLD_SETTLE_SEC = 0.25; // wait for the robot to stop turning before locking

    private DcMotor leftDrive, rightDrive;

    @Override
    public void runOpMode() {
        leftDrive  = hardwareMap.get(DcMotor.class, "left_drive");
        rightDrive = hardwareMap.get(DcMotor.class, "right_drive");

        // One side is mounted mirrored, so it has to be reversed. Swap if needed (checklist step 1).
        leftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        rightDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : new DcMotor[]{leftDrive, rightDrive}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // IMU is optional — if it's not in the config, drive without heading hold
        IMU imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu != null) {
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO, USB)));
            imu.resetYaw();
        }

        boolean holdEnabled = (imu != null);
        boolean holding = false;
        double holdHeading = 0;
        ElapsedTime sinceSteer = new ElapsedTime();
        boolean prevBack = false, prevY = false;

        telemetry.addData("IMU", imu != null ? "found — heading hold ON" : "NOT FOUND — driving without heading hold");
        telemetry.addLine("Robot square to a wall? Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double yaw = (imu != null) ? imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES) : 0;

            // ---- Buttons ----
            if (gamepad1.back && !prevBack && imu != null) {
                imu.resetYaw();
                holding = false;
                gamepad1.rumbleBlips(1);
            }
            if (gamepad1.y && !prevY && imu != null) {
                holdEnabled = !holdEnabled;
                holding = false;
                gamepad1.rumbleBlips(holdEnabled ? 2 : 1);
            }
            prevBack = gamepad1.back;
            prevY = gamepad1.y;

            // ---- Sticks ----
            double scale = MAX_POWER * (gamepad1.right_bumper ? SLOW_MODE : 1.0);
            double drive = -gamepad1.left_stick_y;              // stick up = forward
            double steer = STEER_SIGN * gamepad1.right_stick_x; // stick right = turn right
            if (Math.abs(drive) < STICK_DEADBAND) drive = 0;
            if (Math.abs(steer) < STICK_DEADBAND) steer = 0;

            double left, right;
            if (steer != 0 || !holdEnabled) {
                // Driver is steering (or hold is off): do exactly what the sticks say
                left  = drive + steer;
                right = drive - steer;
                holding = false;
                if (steer != 0) sinceSteer.reset();
            } else {
                // Steer stick centered: lock heading once the robot settles, then hold it
                if (!holding && sinceSteer.seconds() > HOLD_SETTLE_SEC) {
                    holdHeading = yaw;
                    holding = true;
                }
                double correction = 0;
                if (holding && drive != 0) {                    // only correct while moving
                    correction = KP_HOLD * wrap(holdHeading - yaw);  // + = needs to turn left
                }
                left  = drive - correction;
                right = drive + correction;
            }

            setTank(left * scale, right * scale);

            telemetry.addData("Drive / Steer", "%.2f / %.2f %s", drive, steer,
                    gamepad1.right_bumper ? "(SLOW)" : "");
            telemetry.addData("Heading", imu != null ? String.format("%.1f°", yaw) : "no IMU");
            telemetry.addData("Heading hold", !holdEnabled ? "OFF" :
                    holding ? String.format("holding %.1f°", holdHeading) : "waiting");
            telemetry.addData("Motor power L / R", "%.2f / %.2f",
                    leftDrive.getPower(), rightDrive.getPower());
            telemetry.update();
        }
        setTank(0, 0);
    }

    /** Set both sides; if either is over 1, scale both down so the turn is preserved. */
    private void setTank(double left, double right) {
        double max = Math.max(1.0, Math.max(Math.abs(left), Math.abs(right)));
        leftDrive.setPower(left / max);
        rightDrive.setPower(right / max);
    }

    /** Wrap an angle to -180..180. */
    private static double wrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}