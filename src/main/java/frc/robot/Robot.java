// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;


import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityDutyCycle;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends TimedRobot {
  private Command m_autonomousCommand;
  private final TalonFX kraken2;
  private final TalonFX kraken3;
  private final VelocityDutyCycle velocityRequest = new VelocityDutyCycle(0.0);

  private final RobotContainer m_robotContainer;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    // Instantiate our RobotContainer.  This will perform all our button bindings, and put our
    // autonomous chooser on the dashboard.
    SmartDashboard.putNumber("krakenduty", 0.0);
    SmartDashboard.putBoolean("togglefollower", false);
    SmartDashboard.putNumber("GearRatio", 0);
    SmartDashboard.putNumber("krakenrpm", 0.0);

    SmartDashboard.putNumber("1kP", 0.001);
    SmartDashboard.putNumber("1kI", 0.016);
    SmartDashboard.putNumber("1kD", 0.0);
    SmartDashboard.putNumber("1kV", 0.01071);

    SmartDashboard.putNumber("2kP", 0.001);
    SmartDashboard.putNumber("2kI", 0.016);
    SmartDashboard.putNumber("2kD", 0.0);
    SmartDashboard.putNumber("2kV", 0.01);

    kraken2 = new TalonFX(2);
    kraken3 = new TalonFX(3);


    m_robotContainer = new RobotContainer();
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>This runs after the mode specific periodic functions, but before LiveWindow and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.


    CommandScheduler.getInstance().run();
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousInit() {
    m_autonomousCommand = m_robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (m_autonomousCommand != null) {
      m_autonomousCommand.schedule();
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.


    if (m_autonomousCommand != null) {
      m_autonomousCommand.cancel();
    }
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {


    // double kP = SmartDashboard.getNumber("kP", 0.0);
    // double kI = SmartDashboard.getNumber("kD", 0.0);
    // double kD = SmartDashboard.getNumber("kI", 0.0);
    // double kV = SmartDashboard.getNumber("kV", 0.0);
    //double ratio = SmartDashboard.getNumber("GearRatio", 0);

    TalonFXConfiguration cfg1 = new TalonFXConfiguration();
    TalonFXConfiguration cfg2 = new TalonFXConfiguration();

    cfg1.Slot0.kP = SmartDashboard.getNumber("1kP", 0.0);
    cfg1.Slot0.kI = SmartDashboard.getNumber("1kI", 0.0);
    cfg1.Slot0.kD = SmartDashboard.getNumber("1kD", 0.0);
    cfg1.Slot0.kV = SmartDashboard.getNumber("1kV", 0.0);
    //cfg.Feedback.SensorToMechanismRatio = 1.0 / ratio;

    cfg2.Slot0.kP = SmartDashboard.getNumber("2kP", 0.0);
    cfg2.Slot0.kI = SmartDashboard.getNumber("2kI", 0.0);
    cfg2.Slot0.kD = SmartDashboard.getNumber("2kD", 0.0);
    cfg2.Slot0.kV = SmartDashboard.getNumber("2kV", 0.0);

    


    kraken2.getConfigurator().apply(cfg1);
    kraken3.getConfigurator().apply(cfg2);
    

    double velocityRPS1 = kraken2.getVelocity().getValueAsDouble();
    double velocityRPS2 = kraken3.getVelocity().getValueAsDouble();
  
    double velocityRPM1 = velocityRPS1 * 60.0;
    double velocityRPM2 = velocityRPS2 * 60.0;
  
    SmartDashboard.putNumber("Kraken RPM 1", velocityRPM1);
    SmartDashboard.putNumber("Kraken RPM 2", velocityRPM2);

    double targetRpm = SmartDashboard.getNumber("krakenrpm", 0.0);
    double rps = targetRpm / -60.0;
    double rps2 = targetRpm / 60.0;
    kraken2.setControl(velocityRequest.withVelocity(rps));
    kraken3.setControl(velocityRequest.withVelocity(rps2));

    //kraken3.setControl(new Follower(kraken2.getDeviceID(), SmartDashboard.getBoolean("togglefollower", false)));
  }

    
   
  @Override
  public void testInit() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void testPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {}
}
