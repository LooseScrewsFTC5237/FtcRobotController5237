package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;
import static org.firstinspires.ftc.teamcode.Constants.GARDEN_FIRST_SHOOT_POSE;
import static org.firstinspires.ftc.teamcode.Constants.LOADING_SHOOT_POSE;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Alliance;

public class stuff {

    public Pose2d shootPose = GARDEN_FIRST_SHOOT_POSE;
    private CameraTrackingSubsystems cameraTrackingSubsystems;

    public stuff(){
        cameraTrackingSubsystems = new CameraTrackingSubsystems(hardwareMap , telemetry);
    }

    public void setShootPoseToGarden() {
        shootPose = GARDEN_FIRST_SHOOT_POSE;
    }

    public void setShootPoseToLoading(){
        shootPose = LOADING_SHOOT_POSE;
    }

    public Pose2d printShootPose(){
        return shootPose;
    }

    public void checkHive(){
       // if (cameraTrackingSubsystems.seeApirltag(Alliance.BLUE) || cameraTrackingSubsystems.seeApirltag(Alliance.RED && shootPose == GARDEN_FIRST_SHOOT_POSE)){

       // }
    }
}
