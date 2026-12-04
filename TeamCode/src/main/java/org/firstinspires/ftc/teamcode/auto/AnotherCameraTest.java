package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.Constants.GARDEN_BEGIN_POSE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Actions;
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

@Config
@Autonomous
public class AnotherCameraTest extends LinearOpMode {

    protected MecanumDrive drive;
    // TODO: create instances of subsystems
    private IntakeSubsystem intakeSubsystem;
    private ShooterSubsystemAuto shooterSubsystem;
    private FeederSubsystem feederSubsystem;
    private DepollenaterSubsystem depollenaterSubsystem;
    private CameraTrackingSubsystems cameraTrackingSubsystems;
    private Lights lights;

    private double feederOnTime = 3.5;
    private boolean seeAprilTag = false;
    private boolean inLoop = true;
    private double loopTime = 3001;

    @Override
    public void runOpMode() throws InterruptedException {

        telemetry.addData("Status", "Initializing");
        telemetry.update();

        drive = new MecanumDrive(hardwareMap, GARDEN_BEGIN_POSE);
        intakeSubsystem = new IntakeSubsystem(hardwareMap, telemetry);
        shooterSubsystem = new ShooterSubsystemAuto(hardwareMap, telemetry);
        feederSubsystem = new FeederSubsystem(hardwareMap, telemetry);
        cameraTrackingSubsystems = new CameraTrackingSubsystems(hardwareMap, telemetry);
        depollenaterSubsystem = new DepollenaterSubsystem(hardwareMap, telemetry);
        lights = new Lights(hardwareMap);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        Pose2d beginPose = Constants.GARDEN_BEGIN_POSE;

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

        drive.localizer.setPose(GARDEN_BEGIN_POSE);

        seeAprilTag = cameraTrackingSubsystems.seeApirltag(Alliance.BLUE);
        lights.looseScrewsGreen();

        while (loopTime > 0) {
            if (seeAprilTag) {
                Actions.runBlocking(
                        drive.actionBuilder(beginPose)
                                //region block 1
                                .stopAndAdd(() -> lights.turnLeftLockedOnLightOn(0.611))
                                .stopAndAdd(() -> lights.turnRightLockedOnLightOn(0.611))
                                .stopAndAdd(() -> lights.fadeLight())
                                // endregion
                                .build()
                );
            } else {
                Actions.runBlocking(
                        drive.actionBuilder(beginPose)
                                //region block 1
                                .stopAndAdd(() -> lights.turnLeftLockedOnLightOn(0.278))
                                .stopAndAdd(() -> lights.turnRightLockedOnLightOn(0.278))
                                // endregion
                                .build()
                );
            }
            loopTime--;
            sleep(100);
            if (isStopRequested()){
                lights.turnOf();
            }
        }

    }
}
