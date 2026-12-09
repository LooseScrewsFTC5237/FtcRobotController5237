package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.Constants.GARDEN_BEGIN_POSE;
import static org.firstinspires.ftc.teamcode.Constants.GARDEN_FLOWER_POSE;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_APPROACH_HEADING;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_APPROACH_VECTOR;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_HEADING;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_VECTOR;
import static org.firstinspires.ftc.teamcode.Constants.LOADING_BEGIN_POSE;
import static org.firstinspires.ftc.teamcode.Constants.LOADING_FLOWER_APPROACH_POSE;
import static org.firstinspires.ftc.teamcode.Constants.LOADING_FLOWER_POSE;
import static org.firstinspires.ftc.teamcode.Constants.LOADING_PARK_POSE;
import static org.firstinspires.ftc.teamcode.Constants.LOADING_SHOOT_POSE;
import static org.firstinspires.ftc.teamcode.Constants.LOADING_SHOOT_POSE_2;
import static org.firstinspires.ftc.teamcode.Constants.PARK_POSE;
import static org.firstinspires.ftc.teamcode.Constants.TO_BOTTOM;
import static org.firstinspires.ftc.teamcode.Constants.TO_BOTTOM_LEFT;
import static org.firstinspires.ftc.teamcode.Constants.TO_LEFT;
import static org.firstinspires.ftc.teamcode.Constants.TO_RIGHT;
import static org.firstinspires.ftc.teamcode.Constants.TO_TOP;
import static org.firstinspires.ftc.teamcode.Constants.LOADING_FLOWER_POSE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.RaceAction;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.arcrobotics.ftclib.util.Timing;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Alliance;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.CameraTrackingSubsystems;
import org.firstinspires.ftc.teamcode.subsystems.DepollenaterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Lights;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystemAuto;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystemTeleop;

import java.util.Timer;

@Config
@Autonomous
public class LoadingSideAutoBlue extends LinearOpMode {

    protected MecanumDrive drive;
    // TODO: create instances of subsystems
    private IntakeSubsystem intakeSubsystem;
    private ShooterSubsystemAuto shooterSubsystem;
    private FeederSubsystem feederSubsystem;
    private DepollenaterSubsystem depollenaterSubsystem;
    private CameraTrackingSubsystems cameraTrackingSubsystems;
    private Lights lights;
    private Timing.Timer timer = new Timing.Timer(17);

    private double feederOnTime = 3;
    private double feederOnTime_2 = 4;
    private boolean seeAprilTag = false;
    private boolean cameraFlag = false;

    @Override
    public void runOpMode() throws InterruptedException {

        telemetry.addData("Status", "Initializing");
        telemetry.update();

        drive = new MecanumDrive(hardwareMap, LOADING_BEGIN_POSE);
        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetry);
        shooterSubsystem = new ShooterSubsystemAuto(hardwareMap, telemetry);
        feederSubsystem = new FeederSubsystem(hardwareMap, telemetry);
        cameraTrackingSubsystems = new CameraTrackingSubsystems(hardwareMap, telemetry);
        depollenaterSubsystem = new DepollenaterSubsystem(hardwareMap, telemetry);
        lights = new Lights(hardwareMap);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Pose2d beginPose = Constants.LOADING_BEGIN_POSE;

        // Put depollenater up before starting
        Actions.runBlocking(
                drive.actionBuilder(beginPose)
                        .stopAndAdd(() -> depollenaterSubsystem.depollenaterUp())
                        .build()
        );

        telemetry.addData("Status", "Ready. Waiting for start.");
        telemetry.addData("Starting Pose", drive.localizer.getPose());
        telemetry.update();

        waitForStart();

        timer.start();

        drive.localizer.setPose(LOADING_BEGIN_POSE);

        // 1. Setup shooter & intake
        Actions.runBlocking(
                drive.actionBuilder(beginPose)
                        .stopAndAdd(() -> shooterSubsystem.runShooter())
                        .build()
        );

        while (!timer.done() && !cameraFlag) {
            if (seeAprilTag) {
                Actions.runBlocking(
                        drive.actionBuilder(beginPose)
                                .stopAndAdd(() -> lights.turnLeftLockedOnLightOn(0.611))
                                .stopAndAdd(() -> lights.turnRightLockedOnLightOn(0.611))
                                .stopAndAdd(() -> feederSubsystem.runIndexerForward()) // shoot
                                .stopAndAdd(() -> intakeSubsystem.runIntakeForward())
                                .waitSeconds(feederOnTime)
                                .stopAndAdd(() -> intakeSubsystem.stopIntake())
                                .stopAndAdd(() -> feederSubsystem.stopIndexer()) // stop shooting
                                // region block 1

                                .splineToLinearHeading(LOADING_FLOWER_APPROACH_POSE, TO_BOTTOM)
                                .stopAndAdd(() -> depollenaterSubsystem.DepollenaterDown())
                                .waitSeconds(0.3)
                                .stopAndAdd(() -> intakeSubsystem.runIntakeForward()) // turn on right intake
                                .splineToLinearHeading(LOADING_FLOWER_POSE, TO_BOTTOM) // Depollinater down
                                .waitSeconds(2)
                                .stopAndAdd(() -> intakeSubsystem.stopIntake()) // turn off intake

                                // endregion

                                // region block 2
                                .setTangent(TO_TOP)
                                .splineToLinearHeading(LOADING_FLOWER_APPROACH_POSE, TO_BOTTOM)
                                .stopAndAdd(() -> depollenaterSubsystem.depollenaterUp())
                                .waitSeconds(0.3)
                                .setTangent(TO_RIGHT)
                                .splineToLinearHeading(LOADING_SHOOT_POSE, TO_BOTTOM) // depolinator up
                                .stopAndAdd(() -> intakeSubsystem.runIntakeForward())
                                .stopAndAdd(() -> feederSubsystem.runIndexerForward()) // shooter
                                .waitSeconds(feederOnTime_2)
                                .stopAndAdd(() -> intakeSubsystem.stopIntake())
                                .stopAndAdd(() -> feederSubsystem.stopIndexer()) // stop shooter
                                // endregion
                                .build()
                );
                beginPose = LOADING_SHOOT_POSE;

                cameraFlag = true;
            } else {
                Actions.runBlocking(
                        drive.actionBuilder(beginPose)
                                .stopAndAdd(() -> lights.turnLeftLockedOnLightOn(0.28))
                                .stopAndAdd(() -> lights.turnRightLockedOnLightOn(0.28))
                                .build()
                );
            }
            seeAprilTag = cameraTrackingSubsystems.seeApirltag(Alliance.BLUE);
            if (isStopRequested()) {
                lights.turnOf();
            }
        }


        Actions.runBlocking(
            drive.actionBuilder(beginPose)


                    // region block 3
                    .setTangent(TO_TOP)
                    .splineToLinearHeading(LOADING_PARK_POSE,TO_RIGHT)
                    .waitSeconds(1)
                    // endregion

        .build()
        );
    }
}
