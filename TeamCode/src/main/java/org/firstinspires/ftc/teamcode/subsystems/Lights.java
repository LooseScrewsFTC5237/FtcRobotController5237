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
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;


@Disabled
public class Lights {
    private Servo leftLockedOnLight; // not a servo it's a light
    private Servo rightLockedOnLight; // also not a servo it's a light
    GoBildaPrismDriver prism;

    PrismAnimations.Solid solid = new PrismAnimations.Solid(Color.GREEN);
    PrismAnimations.RainbowSnakes rainbowSnakes = new PrismAnimations.RainbowSnakes();

    PrismAnimations.Snakes snakes = new PrismAnimations.Snakes();


    private double lightChange = 0;
    private boolean fadingUp = true;

    public Lights(HardwareMap hwMap) {
        leftLockedOnLight = hwMap.get(Servo.class, "LeftLockedOnLight");
        rightLockedOnLight = hwMap.get(Servo.class, "RightLockedOnLight");
        prism = hwMap.get(GoBildaPrismDriver.class, "prism");

        solid.setBrightness(50);
        solid.setStartIndex(0);
        solid.setStopIndex(12);

        rainbowSnakes.setNumberOfSnakes(2);
        rainbowSnakes.setSnakeLength(3);
        rainbowSnakes.setSpacingBetween(6);
        rainbowSnakes.setSpeed(0.5f);
        

        snakes.setColors(Color.GREEN);

    }

    public void fadeLight() {

        if (lightChange >= 0.055) {
            fadingUp = false;
        } else if (lightChange <= 0) {
            fadingUp = true;
        }

        if (fadingUp) {
            lightChange = lightChange + 0.01;
        } else {
            lightChange = -0.01;
        }

    }

    public void turnLeftLockedOnLightOn(double color) {
        leftLockedOnLight.setPosition(color + lightChange);
    }

    public void turnRightLockedOnLightOn(double color) {
        rightLockedOnLight.setPosition(color + lightChange);
    }

    public void lightStripTest() {
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, solid);
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_1,rainbowSnakes);
    }

    public void

    public void turnOf() {
        prism.clearAllAnimations();
    }
}

