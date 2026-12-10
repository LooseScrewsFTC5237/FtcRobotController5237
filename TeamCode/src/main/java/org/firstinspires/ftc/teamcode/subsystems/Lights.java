package org.firstinspires.ftc.teamcode.subsystems;

import static com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern.BLUE;
import static com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern.COLOR_WAVES_FOREST_PALETTE;
import static com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern.COLOR_WAVES_LAVA_PALETTE;
import static com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern.COLOR_WAVES_OCEAN_PALETTE;
import static com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern.COLOR_WAVES_PARTY_PALETTE;
import static com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern.COLOR_WAVES_RAINBOW_PALETTE;
import static com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern.GREEN;
import static com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern.RED;
import static com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern.YELLOW;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.Direction;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;


@Disabled
public class Lights {
    private Servo leftLockedOnLight; // not a servo it's a light
    private Servo rightLockedOnLight; // also not a servo it's a light
    GoBildaPrismDriver prism;

    PrismAnimations.Solid blue = new PrismAnimations.Solid(Color.BLUE);
    PrismAnimations.Solid red = new PrismAnimations.Solid(Color.RED);
    PrismAnimations.Solid yellow = new PrismAnimations.Solid(Color.YELLOW);
    PrismAnimations.Solid purple = new PrismAnimations.Solid(Color.PURPLE);
    PrismAnimations.RainbowSnakes looseScrewsGreen = new PrismAnimations.RainbowSnakes();
    PrismAnimations.Sparkle sparkle = new PrismAnimations.Sparkle();
    PrismAnimations.Pulse pulse = new PrismAnimations.Pulse();
    PrismAnimations.DroidScan droidScan = new PrismAnimations.DroidScan();
    PrismAnimations.Snakes snakes = new PrismAnimations.Snakes();

    private double lightChange = 0;
    private boolean fadingUp = true;

    public Lights(HardwareMap hwMap) {
        leftLockedOnLight = hwMap.get(Servo.class, "LeftLockedOnLight");
        rightLockedOnLight = hwMap.get(Servo.class, "RightLockedOnLight");
        prism = hwMap.get(GoBildaPrismDriver.class, "prism");

        blue.setBrightness(50);
        blue.setStartIndex(0);
        blue.setStopIndex(35);

        red.setBrightness(50);
        red.setStartIndex(0);
        red.setStopIndex(35);

        yellow.setBrightness(50);
        yellow.setStartIndex(0);
        yellow.setStopIndex(35);

        purple.setBrightness(50);
        purple.setStartIndex(0);
        purple.setStopIndex(35);

        looseScrewsGreen.setNumberOfSnakes(2);
        looseScrewsGreen.setSnakeLength(3);
        looseScrewsGreen.setSpacingBetween(6);
        looseScrewsGreen.setSpeed(0.3f);
        looseScrewsGreen.setStartHue(50);
        looseScrewsGreen.setStopHue(120);
        looseScrewsGreen.setDirection(Direction.Forward);
        looseScrewsGreen.setBackgroundColor(Color.TRANSPARENT);

        sparkle.setPrimaryColor(Color.WHITE);
        sparkle.setSecondaryColor(Color.TRANSPARENT);
        sparkle.setSparkleProbability(10);
        sparkle.setBrightness(100);

        pulse.setPrimaryColor(0,150,0);
        pulse.setSecondaryColor(Color.TRANSPARENT);
        pulse.setPeriod(550);


        droidScan.setPrimaryColor(Color.CYAN);
        droidScan.setSecondaryColor(Color.TRANSPARENT);
        droidScan.setDroidScanStyle(PrismAnimations.DroidScan.DroidScanStyle.BACK_TAIL);
        droidScan.setEyeWidth(5);
        droidScan.setTrailWidth(5);
        droidScan.setSpeed(1F);


        snakes.setColors(new Color(11, 125, 95));



    }

    public void fadeLight() {

//        if (lightChange >= 0.055) {
//            fadingUp = false;
//        } else if (lightChange <= 0) {
//            fadingUp = true;
//        }
//
//        if (fadingUp) {
//            lightChange = lightChange + 0.01;
//        } else {
//            lightChange = -0.01;
//        }

    }

    public void turnLeftLockedOnLightOn(double color) {
        leftLockedOnLight.setPosition(color + lightChange);
    }

    public void turnRightLockedOnLightOn(double color) {
        rightLockedOnLight.setPosition(color + lightChange);
    }

    public void looseScrewsGreen() {
        prism.clearAllAnimations();
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0,looseScrewsGreen);
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_1,pulse);
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_2,droidScan);
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_3,sparkle);
    }

    public void blueAliance() {
        prism.clearAllAnimations();
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0,blue);
    }

    public void redAliance() {
        prism.clearAllAnimations();
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0,red);
    }

    public void purpleLight() {
        prism.clearAllAnimations();
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0,purple);
    }

    public void yellowLight() {
        prism.clearAllAnimations();
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0,yellow);
    }



    public void turnOf() {
        prism.clearAllAnimations();
    }

    public void saveAnamationTo0() {
        prism.saveCurrentAnimationsToArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
    }
}

