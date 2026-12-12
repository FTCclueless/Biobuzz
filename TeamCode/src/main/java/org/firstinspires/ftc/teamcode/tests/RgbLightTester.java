package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.drive.RgbIndicatorLight;

@TeleOp(name = "RGB Light Tester", group = "Test")
public class RgbLightTester extends OpMode {
    private RgbIndicatorLight light;

    @Override
    public void init() {
        light = new RgbIndicatorLight(hardwareMap);
        telemetry.addData("light1", light.isConfigured() ? "Ready" : "Configure light1 as a Servo");
    }

    @Override
    public void loop() {
        light.cycleRandomColors();
        telemetry.addData("light1", light.isConfigured() ? light.getColor() : "Configure light1 as a Servo");
    }

    @Override
    public void stop() {
        light.off();
    }
}
