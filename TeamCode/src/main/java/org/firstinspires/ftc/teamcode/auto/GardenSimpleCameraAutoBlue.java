package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.Constants.GARDEN_BEGIN_POSE;
import static org.firstinspires.ftc.teamcode.Constants.GARDEN_FIRST_SHOOT_POSE;
import static org.firstinspires.ftc.teamcode.Constants.GARDEN_FLOWER_APPROACH_POSE;
import static org.firstinspires.ftc.teamcode.Constants.GARDEN_FLOWER_POSE;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_APPROACH_HEADING;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_APPROACH_VECTOR;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_APPROACH_VECTOR_2;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_HEADING;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_POSE;
import static org.firstinspires.ftc.teamcode.Constants.INTAKE_GARDEN_VECTOR;
import static org.firstinspires.ftc.teamcode.Constants.PARK_POSE;
import static org.firstinspires.ftc.teamcode.Constants.SLOW_VEL;
import static org.firstinspires.ftc.teamcode.Constants.TO_BOTTOM;
import static org.firstinspires.ftc.teamcode.Constants.TO_LEFT;
import static org.firstinspires.ftc.teamcode.Constants.TO_RIGHT;
import static org.firstinspires.ftc.teamcode.Constants.TO_TOP;
import static org.firstinspires.ftc.teamcode.Constants.TO_TOP_RIGHT;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.roadrunner.Pose2d;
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
    private Lights lights;
    private Timing.Timer timer = new Timing.Timer(17);
    private double feederOnTime = 3.5;

    private Pose2d currentPose = GARDEN_BEGIN_POSE;
    private boolean  seeAprilTag = false;
    private enum RobotState{
        START,
        SEE_TAG,
        KEEP_CHECKING,
        PARK,
        SHOOT_PARK,
        DONE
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
        timer.start();
        drive.localizer.setPose(GARDEN_BEGIN_POSE);

        while (opModeIsActive()) {


            switch (currentState) {

                // region start
                case START:
                    Actions.runBlocking(
                            drive.actionBuilder(currentPose)
                                    // region shoot
                                    .stopAndAdd(() -> shooterSubsystem.changeShooterSpeedTo(1490))
                                    .stopAndAdd(() -> shooterSubsystem.runShooter())
                                    .splineToLinearHeading(GARDEN_FIRST_SHOOT_POSE, Math.toRadians(0))
                                    .waitSeconds(0.75)
                                    .stopAndAdd(() -> feederSubsystem.runIndexerForward())
                                    .stopAndAdd(() -> intakeSubsystem.runIntakeForward())
                                    .waitSeconds(feederOnTime)
                                    .stopAndAdd(() -> feederSubsystem.stopIndexer())
                                    .stopAndAdd(() -> intakeSubsystem.stopIntake())
                                    // endregion

                                    // region intake garden
                                    .stopAndAdd(() -> intakeSubsystem.runIntakeForward())
                                    .strafeToSplineHeading(INTAKE_GARDEN_APPROACH_VECTOR_2, INTAKE_GARDEN_HEADING) // intake
                                    //.strafeToSplineHeading(INTAKE_GARDEN_VECTOR, INTAKE_GARDEN_HEADING, SLOW_VEL) // intake
                                    .splineToLinearHeading(INTAKE_GARDEN_POSE, TO_LEFT)
                                    //.waitSeconds(0.5)
                                    .stopAndAdd(() -> intakeSubsystem.stopIntake()) // turn off intake
                                    // endregion

                                    // region go to camera check
                                    .splineToLinearHeading(GARDEN_FIRST_SHOOT_POSE, TO_LEFT)
                                    // endregion

                                    .build()
                    );

                    currentPose = GARDEN_FIRST_SHOOT_POSE;

                    if (cameraTrackingSubsystems.seeApirltag(Alliance.BLUE)) {
                        currentState = RobotState.SEE_TAG;
                        lights.purpleLight();
                    } else {
                        currentState = RobotState.KEEP_CHECKING;
                        lights.yellowLight();
                    }

                    break;
                // endregion

                case SEE_TAG:
                    Actions.runBlocking(
                            drive.actionBuilder(currentPose)
                                    // region shoot
                                    .setTangent(TO_LEFT)
                                    .stopAndAdd(() -> feederSubsystem.runIndexerForward())
                                    .stopAndAdd(() -> intakeSubsystem.runIntakeForward())
                                    .waitSeconds(feederOnTime)
                                    .stopAndAdd(() -> feederSubsystem.stopIndexer())
                                    .stopAndAdd(() -> intakeSubsystem.stopIntake())
                                    // endregion
                                    // region intake flower
                                    .setTangent(TO_RIGHT)
                                    .splineToLinearHeading(GARDEN_FLOWER_APPROACH_POSE, TO_BOTTOM)
                                    .stopAndAdd(() -> depollenaterSubsystem.DepollenaterDown())
                                    .stopAndAdd(() -> intakeSubsystem.runIntakeForward())
                                    .setTangent(TO_RIGHT)
                                    .splineToLinearHeading(GARDEN_FLOWER_POSE, TO_RIGHT, SLOW_VEL)
                                    .waitSeconds(1.5)
                                    .setTangent(TO_LEFT)
                                    .splineToLinearHeading(GARDEN_FLOWER_APPROACH_POSE, TO_LEFT)
                                    .stopAndAdd(() -> depollenaterSubsystem.depollenaterUp())
                                    .stopAndAdd(() -> intakeSubsystem.stopIntake())
                                    // endregion
                                    // region camera check
                                    .setTangent(TO_TOP)
                                    .splineToLinearHeading(GARDEN_FIRST_SHOOT_POSE, TO_LEFT)
                                    // endregion
                                    .build()
                    );
                    currentPose = GARDEN_FIRST_SHOOT_POSE;


                    if (cameraTrackingSubsystems.seeApirltag(Alliance.BLUE)){
                        currentState = RobotState.SHOOT_PARK;
                    } else {
                        currentState = RobotState.PARK;

                    }



                    break;

                case KEEP_CHECKING:
                    lights.blueAliance();
                    while (!seeAprilTag && !timer.done()) {
                        seeAprilTag = cameraTrackingSubsystems.seeApirltag(Alliance.BLUE);
                    }
                    if (cameraTrackingSubsystems.seeApirltag(Alliance.BLUE)) {
                        currentState = RobotState.SEE_TAG;
                    } else {
                        currentState = RobotState.PARK;
                    }
                    break;

                case PARK:
                    Actions.runBlocking(
                            drive.actionBuilder(currentPose)
                                    // region park
                                    .setTangent(TO_RIGHT)
                                    .splineToLinearHeading(PARK_POSE, TO_BOTTOM)
                                    // endregion

                                    .build()
                    );
                    currentState = RobotState.DONE;
                    break;

                case SHOOT_PARK:
                    Actions.runBlocking(
                            drive.actionBuilder(currentPose)
                                    // region shoot
                                    .stopAndAdd(() -> feederSubsystem.runIndexerForward())
                                    .stopAndAdd(() -> intakeSubsystem.runIntakeForward())
                                    .waitSeconds(feederOnTime)
                                    .stopAndAdd(() -> feederSubsystem.stopIndexer())
                                    .stopAndAdd(() -> intakeSubsystem.stopIntake())
                                    // endregion
                                    .build()
                    );
                    currentPose = GARDEN_FIRST_SHOOT_POSE;
                    currentState = RobotState.PARK;
                    break;

                case DONE:

                    break;
            }
        }

    }
}
