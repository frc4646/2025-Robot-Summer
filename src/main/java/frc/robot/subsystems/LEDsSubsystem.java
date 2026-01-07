// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Percent;
import static edu.wpi.first.units.Units.Seconds;

import frc.robot.configuration.Constants;

import edu.wpi.first.wpilibj.AddressableLED;
import edu.wpi.first.wpilibj.AddressableLEDBuffer;
import edu.wpi.first.wpilibj.LEDPattern;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.simulation.AddressableLEDSim;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class LEDsSubsystem extends SubsystemBase
{
    /** Creates a new LEDs. */
    private AddressableLED LEDs;
    private AddressableLEDBuffer LEDBuffer;
    private LEDPattern pattern;
    private Color color;
    private AddressableLEDSim LEDsim;

    public LEDsSubsystem()
    {
        LEDs = new AddressableLED(0);
        LEDBuffer = new AddressableLEDBuffer(27);
        LEDs.setLength(LEDBuffer.getLength());
        LEDs.setData(LEDBuffer);
        LEDs.start();

        pattern = LEDPattern
                .solid(CorrectColor(Constants.LEDs.DISABLED_COLOR));

        if (RobotBase.isSimulation())
        {
            LEDsim = new AddressableLEDSim(LEDs);
            LEDsim.setRunning(true);
        }
    }

    private Color CorrectColor(Color original)
    {
        return new Color(original.green, original.red, original.blue);
    }

    public void solidColor(Color color)
    {
        pattern = LEDPattern.solid(CorrectColor(color));
        this.color = color;
        pattern.applyTo(LEDBuffer);
        LEDs.setData(LEDBuffer);
    }

    public void solidCurrentColor()
    {
        pattern = LEDPattern.solid(CorrectColor(color));
        pattern.applyTo(LEDBuffer);
        LEDs.setData(LEDBuffer);
    }

    public void gradientColor(Color colorOne, Color colorTwo)
    {
        pattern = LEDPattern.gradient(LEDPattern.GradientType.kDiscontinuous, CorrectColor(colorOne), CorrectColor(colorTwo));
        pattern.applyTo(LEDBuffer);
        LEDs.setData(LEDBuffer);
    }

    public void blinkingCurrentColor()
    {
        LEDPattern base = LEDPattern.solid(CorrectColor(color));
        pattern = base.blink(Seconds.of(.25));
        pattern.applyTo(LEDBuffer);
        LEDs.setData(LEDBuffer);
    }

    public void progressBar(Color color)
    {
        // Color might work?? Double check progressBar code
        LEDPattern base = LEDPattern.solid(CorrectColor(color));
        LEDPattern mask = LEDPattern.progressMaskLayer(() -> 20);
        pattern = base.mask(mask);
        pattern.applyTo(LEDBuffer);
        LEDs.setData(LEDBuffer);
    }

    public void progressBarNoColor()
    {
        pattern = LEDPattern.progressMaskLayer(() -> 20);
        pattern.applyTo(LEDBuffer);
        LEDs.setData(LEDBuffer);
    }

    public void breathing(Color color)
    {
        LEDPattern base = LEDPattern.solid(CorrectColor(color));
        pattern = base.breathe(Seconds.of(1.5));
        pattern.applyTo(LEDBuffer);
        LEDs.setData(LEDBuffer);
    }

    public void scrolling(Color colorOne, Color colorTwo)
    {
        LEDPattern base = LEDPattern.gradient(LEDPattern.GradientType.kDiscontinuous, CorrectColor(colorOne), CorrectColor(colorTwo));
        pattern = base.scrollAtRelativeSpeed(Percent.per(Seconds).of(25));
        pattern.applyTo(LEDBuffer);
        LEDs.setData(LEDBuffer);
    }

    @Override
    public void periodic()
    {
        // pattern.applyTo(LEDBuffer);
        // This method will be called once per scheduler run
        LEDs.setData(LEDBuffer);
    }

    public Command runPattern(LEDPattern pattern)
    {
        return run(() -> pattern.applyTo(LEDBuffer));
    }
}
