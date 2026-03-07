// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.DegreesPerSecondPerSecond;
import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Configs;
import frc.robot.Configs.LauncherSubsystemConfig;
import frc.robot.Constants.LauncherConstants;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.SmartMechanism;
import yams.mechanisms.config.FlyWheelConfig;
import yams.mechanisms.velocity.FlyWheel;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import yams.motorcontrollers.local.SparkWrapper;

//import frc.robot.subsystems.BangBangSubsystem;

public class LauncherSubsystem extends SubsystemBase {

  
  public static LauncherSubsystem mInstance;
  public static LauncherSubsystem getInstance() {
    if (mInstance == null) {
      mInstance = new LauncherSubsystem();
    }
    return mInstance;
  }

  // Vendor motor controller objects.
  public final SparkFlex launcherFlex; //Spark for the Flywheel of the launcher
  public SmartMotorController sparkSmartMotorController;
  private FlyWheel shooter;
  private final SparkMax indexerSpark;
  private final SparkMax elevatorSpark;
  private final SparkMax intakeSpark;
  
  /*private SmartMotorControllerConfig motorConfig = new SmartMotorControllerConfig(this)
    // Feedback Constants (PID Constants)
    .withClosedLoopController(0.00016541, 0, 0, RPM.of(5000), RotationsPerSecondPerSecond.of(2500))
    // Gearing from the motor rotor to final shaft.
    // In this example GearBox.fromReductionStages(3,4) is the same as GearBox. fromStages("3:1","4:1") which corresponds to the gearbox attached to your motor.
    // You could also use .withGearing(12) which does the same thing.
    // Motor properties to prevent over currenting.
    .withGearing(new MechanismGearing(GearBox.fromReductionStages(3, 4)))
    .withIdleMode(MotorMode.COAST)
    // Telemetry name and verbosity level
    .withTelemetry("ShooterMotor", TelemetryVerbosity.HIGH)
    .withStatorCurrentLimit(Amps.of(40))   
    .withMotorInverted(false) 
    //.withSimClosedLoopController(0.00016541, 0, 0, DegreesPerSecond.of(90), DegreesPerSecondPerSecond.of(45))
    .withClosedLoopRampRate(Seconds.of(0.25))
    .withOpenLoopRampRate(Seconds.of(0.25))
    .withFeedforward(new SimpleMotorFeedforward(0.27937, 0.089836, 0.014557))
    .withSimFeedforward(new SimpleMotorFeedforward(0.27937, 0.089836, 0.014557))
    .withControlMode(ControlMode.CLOSED_LOOP)

    //.withSimClosedLoopController(0.00016541, 0, 0)
    // Feedforward Constants
    //.withFeedforward(new SimpleMotorFeedforward(0, 0, 0))
    //.withClosedLoopRampRate(Seconds.of(0.25))
    //.withOpenLoopRampRate(Seconds.of(0.25))
    ;*/

    
  

  //public final RelativeEncoder launcherEncoder; //Encoder for the Flywheel
  public final RelativeEncoder indexerEncoder; //Encoder for the indexer
  public final RelativeEncoder elevatorEncoder; //Encoder for the elevator
  public final RelativeEncoder intakeEncoder; //Encoder for the intake
  //public final SparkClosedLoopController launcherPIDController; //PID controller for the Flywheel
  public final SparkClosedLoopController indexerPIDController; //PID controller for the indexer
  public final SparkClosedLoopController elevatorPIDController; //PID controller for the elevator
  public final SparkClosedLoopController intakePIDController; //PID controller for the intake
  public static boolean runMotors = false; //Flag to indicate if the motors are running

     /**
   * Gets the current velocity of the shooter.
   *
   * @return Shooter velocity.
   */
  public AngularVelocity getVelocity() {return shooter.getSpeed();}

  /**
   * Set the shooter velocity.
   *
   * @param speed Speed to set.
   * @return {@link edu.wpi.first.wpilibj2.command.RunCommand}
   */
  //public Command setVelocity(AngularVelocity speed) {return shooter.run(speed);}
  public Command setVelocity(AngularVelocity speed) {return shooter.setSpeed(speed);}
  
  /**
   * Set the shooter velocity setpoint.
   *
   * @param speed Speed to set
   */
  public void setVelocitySetpoint(AngularVelocity speed) {shooter.setMechanismVelocitySetpoint(speed);}
  
  /**
   * Set the dutycycle of the shooter.
   *
   * @param dutyCycle DutyCycle to set.
   * @return {@link edu.wpi.first.wpilibj2.command.RunCommand}
   */
  public Command set(double dutyCycle) {return shooter.set(dutyCycle);}

  @Override
  public void periodic() {
    // Put motor status variable on the SmartDashboard
    SmartDashboard.putBoolean("runMotors", runMotors);
    // This method will be called once per scheduler run
    shooter.updateTelemetry();
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
    shooter.simIterate();
  }

  BangBangSubsystem BBsubsys = BangBangSubsystem.getInstance();

  /** Creates a new ExampleSubsystem. */
  public LauncherSubsystem() {
    //launcherEncoder = launcherFlex.getEncoder(); //Get the Flywheel encoder
    //launcherPIDController = launcherFlex.getClosedLoopController(); //Get the Flywheel PID controller

    //launcherFlex.configure(Configs.LauncherSubsystem.launcherConfig, ResetMode.kResetSafeParameters,PersistMode.kPersistParameters); //Configure the Flywheel Spark
    //launcherFlex.configure(Configs.LauncherSubsystem.launcherConfig, ResetMode.kResetSafeParameters,PersistMode.kPersistParameters); //Configure the Flywheel Spark
    // Create our SmartMotorController from our Spark and config with the NEO.

    launcherFlex = new SparkFlex(LauncherConstants.LauncherCanID, MotorType.kBrushless);

    SmartMotorControllerConfig launcherYamsConfig = Configs.LauncherSubsystemConfig.launcherYamsConfig;
    launcherYamsConfig.withSubsystem(this);
    sparkSmartMotorController = new SparkWrapper(launcherFlex, DCMotor.getNeoVortex(1), launcherYamsConfig);

    //FlyWheelConfig shooterFwConfig = Configs.LauncherSubsystemConfig.launcherFWConfig;
    //shooterFwConfig.withSmartMotorController(sparkSmartMotorController);
    //shooterFwConfig.applyConfig();
    FlyWheelConfig shooterFwConfig = new FlyWheelConfig(sparkSmartMotorController)
    // Diameter of the flywheel.
        .withDiameter(Inches.of(4))
        // Mass of the flywheel.
        .withMass(Pounds.of(1))
        // Maximum speed of the shooter.
        //.withUpperSoftLimit(RPM.of(1000))
        // Telemetry name and verbosity for the arm.
        .withTelemetry("ShooterMech", TelemetryVerbosity.HIGH)
        .withSoftLimit(RPM.of(-500), RPM.of(500))
        ;


     // .withSmartMotorController(sparkSmartMotorController)
     // .with
    /*// Diameter of the flywheel.
    .withDiameter(Inches.of(4))
    // Mass of the flywheel.
    .withMass(Pounds.of(1))
    // Maximum speed of the shooter.
    //.withUpperSoftLimit(RPM.of(1000))
    // Telemetry name and verbosity for the arm.
    .withTelemetry("ShooterMech", TelemetryVerbosity.HIGH)
    .withSoftLimit(RPM.of(-500), RPM.of(500));*/

    // Shooter Mechanism
    shooter = new FlyWheel(shooterFwConfig);

    //Indexer
    indexerSpark  = new SparkMax(LauncherConstants.IndexerCanID, MotorType.kBrushless); //Spark for the indexer of the launcher
    indexerSpark.configure(Configs.LauncherSubsystemConfig.indexerConfig, ResetMode.kResetSafeParameters,PersistMode.kPersistParameters); //Configure the indexer Spark
    indexerEncoder = indexerSpark.getEncoder(); //Get the indexer encoder
    indexerPIDController = indexerSpark.getClosedLoopController(); //Get the indexer PID controller

    //Elevator
    elevatorSpark = new SparkMax(LauncherConstants.ElevatorCanID, MotorType.kBrushless); //Create the elevator Spark object
    elevatorEncoder = elevatorSpark.getEncoder(); //Get the elevator encoder
    elevatorPIDController = elevatorSpark.getClosedLoopController(); //Get the elevator PID controller

    intakeSpark = new SparkMax(LauncherConstants.IntakeCanID, MotorType.kBrushless); //Spark for the intake of the robot
    intakeSpark.configure(Configs.LauncherSubsystemConfig.intakeConfig, ResetMode.kResetSafeParameters,PersistMode.kPersistParameters); //Configure the intake Spark    
    intakeEncoder = intakeSpark.getEncoder(); //Get the intake encoder
    intakePIDController = intakeSpark.getClosedLoopController(); //Get the intake PID controller
    
    //Initialize all of the SmartDashboard values to be used for I/O
    SmartDashboard.putNumber("LauncherPowerLevel", SmartDashboard.getNumber("LauncherPowerLevel", 0.0));
    SmartDashboard.putNumber("IndexerPowerLevel", SmartDashboard.getNumber("IndexerPowerLevel", 0.0));
    SmartDashboard.putNumber("ElevatorPowerLevel", SmartDashboard.getNumber("ElevatorPowerLevel", 0.0));
    SmartDashboard.putNumber("IntakePowerLevel", SmartDashboard.getNumber("IntakeLevel", 0.0));
    SmartDashboard.putBoolean("Launch with PID", SmartDashboard.getBoolean("Launch with PID", false));
    SmartDashboard.putBoolean("Launch with BB", SmartDashboard.getBoolean("Launch with BB", false));
    SmartDashboard.putNumber("Launch P", SmartDashboard.getNumber("Launch P", 0.0));
    SmartDashboard.putNumber("Launch I", SmartDashboard.getNumber("Launch I", 0.0));
    SmartDashboard.putNumber("Launch D", SmartDashboard.getNumber("Launch D", 0.0));
    SmartDashboard.putNumber("Launch Target Speed", SmartDashboard.getNumber("Launch Target Speed", 0.0));
    SmartDashboard.putBoolean("Index with PID", SmartDashboard.getBoolean("Index with PID", false));    
    SmartDashboard.putNumber("Indexer P", SmartDashboard.getNumber("Indexer P", 0.0));
    SmartDashboard.putNumber("Indexer I", SmartDashboard.getNumber("Indexer I", 0.0));
    SmartDashboard.putNumber("Indexer D", SmartDashboard.getNumber("Indexer D", 0.0));
    SmartDashboard.putNumber("Indexer Target Speed", SmartDashboard.getNumber("Indexer Target Speed", 0.0));
    SmartDashboard.putBoolean("Elevate with PID", SmartDashboard.getBoolean("Elevate with PID", false));
    SmartDashboard.putNumber("Elevate P", SmartDashboard.getNumber("Elevate P", 0.0));
    SmartDashboard.putNumber("Elevate I", SmartDashboard.getNumber("Elevate I", 0.0));
    SmartDashboard.putNumber("Elevate D", SmartDashboard.getNumber("Elevate D", 0.0));
    SmartDashboard.putNumber("Elevate Target Speed", SmartDashboard.getNumber("Elevate Target Speed", 0.0));
    SmartDashboard.putBoolean("Intake with PID", SmartDashboard.getBoolean("Intake with PID", false));
    SmartDashboard.putNumber("Intake P", SmartDashboard.getNumber("Intake P", 0.0));
    SmartDashboard.putNumber("Intake I", SmartDashboard.getNumber("Intake I", 0.0));
    SmartDashboard.putNumber("Intake D", SmartDashboard.getNumber("Intake D", 0.0));
    SmartDashboard.putNumber("Intake Target Speed", SmartDashboard.getNumber("Intake Target Speed", 0.0));
  }

  public void runMotorsCmd() {
    runMotors = !runMotors; //toggle the motor flag
    if(runMotors) { //Starting the motors chosen on the SmartDashboard
      if(SmartDashboard.getBoolean("Launch with PID", false)) { //Use PID for the Flywheel?
        Configs.LauncherSubsystemConfig.launcherConfig.closedLoop
          .p(SmartDashboard.getNumber("Launch P", 0.0)) //Get the PID values from the SmartDashboard
          .i(SmartDashboard.getNumber("Launch I", 0.0))
          .d(SmartDashboard.getNumber("Launch D", 0.0));
        launcherFlex.configure(Configs.LauncherSubsystemConfig.launcherConfig,ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters); //Push the PID values to the Spark
        //launcherPIDController.setSetpoint(SmartDashboard.getNumber("Launch Target Speed", 0.0), ControlType.kVelocity); //Set the setpoint for the PID controller
      } else { //Use BangBang for the Flywheel?
        if(SmartDashboard.getBoolean("Launch with BB", false)) {
          System.out.printf("Calling BangBangControl: %f\n", SmartDashboard.getNumber("Launch Target Speed", 0.0));
          BBsubsys.setpoint = SmartDashboard.getNumber("Launch Target Speed", 0.0);
          BBsubsys.enableBangBang = true;
        } else { // Run Flywheel with set voltage
          launcherFlex.set(SmartDashboard.getNumber("LauncherPowerLevel", 0));
        }
      }
      if(!SmartDashboard.getBoolean("Index with PID", false)) //Run the indexer with set voltage?  
        indexerSpark.set(SmartDashboard.getNumber("IndexerPowerLevel", 0));
      else { //Run indexer with PID
        Configs.LauncherSubsystemConfig.indexerConfig.closedLoop
          .p(SmartDashboard.getNumber("Indexer P", 0.0)) //Get the PID values from the SmartDashboard
          .i(SmartDashboard.getNumber("Indexer I", 0.0))
          .d(SmartDashboard.getNumber("Indexer D", 0.0));
        indexerSpark.configure(Configs.LauncherSubsystemConfig.indexerConfig,ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters); //Push the PID values to the Spark
        //indexerPIDController.setSetpoint(SmartDashboard.getNumber("Indexer Target Speed", 0.0), ControlType.kVelocity); //Set the setpoint for the PID controller
      }
      if(!SmartDashboard.getBoolean("Elevate with PID", false))
        elevatorSpark.set(SmartDashboard.getNumber("ElevatorPowerLevel", 0));
      else {
        Configs.LauncherSubsystemConfig.elevatorConfig.closedLoop
          .p(SmartDashboard.getNumber("Elevate P", 0.0)) //Get the PID values from the SmartDashboard
          .i(SmartDashboard.getNumber("Elevate I", 0.0))
          .d(SmartDashboard.getNumber("Elevate D", 0.0));
        elevatorSpark.configure(Configs.LauncherSubsystemConfig.elevatorConfig,ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters); //Push the PID values to the Spark
        //elevatorPIDController.setSetpoint(SmartDashboard.getNumber("Elevate Target Speed", 0.0), ControlType.kVelocity); //Set the setpoint for the PID controller
      }
      if(!SmartDashboard.getBoolean("Intake with PID", false))
        intakeSpark.set(SmartDashboard.getNumber("IntakePowerLevel", 0));
      else {
        Configs.LauncherSubsystemConfig.intakeConfig.closedLoop
          .p(SmartDashboard.getNumber("Intake P", 0.0)) //Get the PID values from the SmartDashboard
          .i(SmartDashboard.getNumber("Intake I", 0.0))
          .d(SmartDashboard.getNumber("Intake D", 0.0));
        intakeSpark.configure(Configs.LauncherSubsystemConfig.intakeConfig,ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters); //Push the PID values to the Spark
        //intakePIDController.setSetpoint(SmartDashboard.getNumber("Intake Target Speed", 0.0), ControlType.kVelocity); //Set the setpoint for the PID controller
      }
    } else {
      if(SmartDashboard.getBoolean("Launch with BB", false)) { //Flywheel running with BangBang
        BBsubsys.setpoint = 0;
        BBsubsys.enableBangBang = false;
      }
      launcherFlex.set(0);  //Set the output to 0
      indexerSpark.set(0);  //Setting the PID to a zero setpoint caused problems with the PID
      elevatorSpark.set(0); //so just set the output to 0
      intakeSpark.set(0);
    }
  }

  /*public void BangBangControl(SparkFlex controller, RelativeEncoder encoder, double speed, boolean stop) {
    System.out.printf("Entered BangBangControl\n");
    if(stop)  //being asked to stop the flywheel
      controller.set(0);
    else {
      if(encoder.getVelocity() < speed) //If the flywheel speed is less than the desired speed
        controller.set(1);  //Give the flywheel full power
      else
        controller.set(0);  //Cut the power and let it coast
    }
  }*/

  /**
   * Example command factory method.
   *
   * @return a command
   */
  public Command exampleMethodCommand() {
    // Inline construction of command goes here.
    // Subsystem::RunOnce implicitly requires `this` subsystem.
    return runOnce(
        () -> {
          /* one-time action goes here */
        });
  }
}
