package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.Constants.GARDEN_BEGIN_POSE;
import static org.firstinspires.ftc.teamcode.Constants.GARDEN_FIRST_SHOOT_POSE;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_APPROACH_HEADING;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_APPROACH_VECTOR;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_APPROACH_VECTOR_2;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_HEADING;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_VECTOR;
import static org.firstinspires.ftc.teamcode.Constants.SLOW_VEL;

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
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystemAuto;

@Config
@Autonomous(name = "Garden Camera Simple Blue")
public class GardenSimpleCameraAutoBlue extends LinearOpMode {

    protected MecanumDrive drive;
    // TODO: create instances of subsystems
    private IntakeSubsystem intakeSubsystem;
    private ShooterSubsystemAuto shooterSubsystem;
    private FeederSubsystem feederSubsystem;
    private DepollenaterSubsystem depollenaterSubsystem;
    private CameraTrackingSubsystems cameraTrackingSubsystems;

    private double feederOnTime = 3.5;

    private enum RobotState{
        START,
        SEE_TAG,
        KEEP_CHECKING,
        PARK,
        SHOOT_PARK
    }
    private RobotState currentState = RobotState.START;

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

        switch (currentState){

            // region start
            case START:
                Actions.runBlocking(
                        drive.actionBuilder(beginPose)
                                // region shoot
                                .stopAndAdd(() -> shooterSubsystem.runShooter())
                                .splineToLinearHeading(GARDEN_FIRST_SHOOT_POSE,Math.toRadians(0))
                                .waitSeconds(0.75)
                                .stopAndAdd(() -> feederSubsystem.runIndexerForward())
                                .stopAndAdd(() -> intakeSubsystem.runIntakeForward())
                                .waitSeconds(feederOnTime)
                                .stopAndAdd(() -> feederSubsystem.stopIndexer())
                                // endregion

                                // region intake garden
                                .strafeToSplineHeading(INTAKE_GARDEN_APPROACH_VECTOR_2, INTAKE_GARDEN_HEADING) // intake
                                .strafeToSplineHeading(INTAKE_GARDEN_VECTOR, INTAKE_GARDEN_HEADING, SLOW_VEL) // intake
                                .waitSeconds(0.5)
                                .stopAndAdd(() -> intakeSubsystem.stopIntake()) // turn off intake
                                // endregion

                                // region go to camera check
                                .splineToLinearHeading(GARDEN_FIRST_SHOOT_POSE,Math.toRadians(0))
                                // endregion

                                .build()
                );

                if (cameraTrackingSubsystems.seeApirltag(Alliance.BLUE)){
                    currentState = RobotState.SEE_TAG;
                } else {
                    currentState = RobotState.KEEP_CHECKING;
                }

                break;
            // endregion

            case SEE_TAG:
                Actions.runBlocking(
                        drive.actionBuilder(beginPose)


                                .build()
                );
                break;

            case KEEP_CHECKING:
                Actions.runBlocking(
                        drive.actionBuilder(beginPose)


                                .build()
                );
                break;

            case PARK:
                Actions.runBlocking(
                        drive.actionBuilder(beginPose)


                                .build()
                );
                break;

            case SHOOT_PARK:
                Actions.runBlocking(
                        drive.actionBuilder(beginPose)


                                .build()
                );
                break;
        }


    }
}
