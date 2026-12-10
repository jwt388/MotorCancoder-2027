// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;

import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.framework.TimedRobot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.telemetry.Telemetry;
import frc.sim.RobotModel;

/**
 * The VM is configured to automatically run this class, and to call the functions corresponding to
 * each mode, as described in the TimedRobot documentation. If you change the name of this class or
 * the package after creating this project, you must also update the build.gradle file in the
 * project.
 */
public class Robot extends TimedRobot {
  private Command autonomousCommand;
  private final RobotContainer robotContainer;
  
  private final CANBus CANBUS = new CANBus(CANPort.CAN_S1);

  private final CANcoder cancoder = new CANcoder(3, CANBUS);
    
  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {


    // Start recording to data log
    DataLogManager.start();

    // Record both DS control and joystick data
    DriverStation.startDataLog(DataLogManager.getLog());

    // Instantiate our RobotContainer.  This will perform all our button bindings, and put our
    // autonomous chooser on the dashboard.
    robotContainer = new RobotContainer();

        /* Configure CANcoder */
    var toApply = new CANcoderConfiguration();

    /*
     * User can change the configs if they want, or leave it empty for
     * factory-default
     */
    cancoder.getConfigurator().apply(toApply);

    /* Speed up signals to an appropriate rate */
    BaseStatusSignal.setUpdateFrequencyForAll(100, cancoder.getPosition(), cancoder.getVelocity());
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

    robotContainer.updateTelemetry();

         /**
       * getPosition automatically calls refresh(), no need to manually refresh.
       * 
       * StatusSignalValues also have the toString method implemented, to provide
       * a useful print of the signal.
       */
      var angle = cancoder.getPosition();
      Telemetry.log("Cancoder Angle", angle.getValue());
      Telemetry.log("Latency1", angle.getTimestamp().getLatency());

      /**
       * Get the velocity StatusSignalValue without refreshing
       */
      var vel = cancoder.getVelocity(false);
      /* This time wait for the signal to reduce latency */
      vel.waitForUpdate(0.020); // Wait up to our period
      /**
       * This uses the explicit getValue and getUnits functions to log, even though it's not
       * necessary for the ostream print
       */
      Telemetry.log("Cancoder Velocity", vel.getValue());
      Telemetry.log("Latency2", vel.getTimestamp().getLatency()); 
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {

    if (isSimulation() && simModel != null) {
      simModel.reset();
    }

    CommandScheduler.getInstance().cancelAll();
    this.robotContainer.disableSubsystems();
  }

  @Override
  public void disabledPeriodic() {
    // Add code to run repeatedly while disabled.
  }

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();

    // schedule the autonomous command (example)
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
    // Add code to run repeatedly during Autonomous mode.
  }

  @Override
  public void autonomousExit() {
    // This makes sure that the autonomous stops running when
    // autonomous mode ends. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  /** This function is called once each time the robot enters operator control. */
  @Override
  public void teleopInit() {}

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {
    // Add code to run repeatedly during Teleop mode.
  }

  /** This function is called once at the start of utility mode. */
  @Override
  public void utilityInit() {
    // Cancels all running commands at the start of utility mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during utility mode. */
  @Override
  public void utilityPeriodic() {}

  /*
   * This set of functions is for simulation support only, and is not called on
   * the real robot. Put plant-model related functionality here. For training
   * purposes, students should not have to modify this functionality.
   */

  // Simple robot plant model for simulation purposes
  RobotModel simModel;

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {

    // Add code to run when the robot is initialized during simulations.
    simModel = new RobotModel(this);
  }

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
    // Add code to run repeatedly during simulations.
    if (isSimulation() && simModel != null) {
      simModel.update();
    }
  }

  public RobotContainer getRobotContainer() {
    return robotContainer;
  }
}
