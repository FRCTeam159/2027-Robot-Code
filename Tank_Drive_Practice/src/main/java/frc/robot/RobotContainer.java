// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.XboxController;
import frc.robot.commands.DriveWithGamepad;
import frc.robot.subsystems.Drivetrain;

public class RobotContainer {
  private final XboxController controller = new XboxController(0);
  private final Drivetrain drivetrain = new Drivetrain();

  private final DriveWithGamepad driveWithGamepad = new DriveWithGamepad(drivetrain, controller);

  public RobotContainer(){
    drivetrain.setDefaultCommand(driveWithGamepad);
  }

  public void robotInit(){
    drivetrain.init();
  }

  public void teleopInit(){
  }
}
