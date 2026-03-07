package frc.robot;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.*;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Pounds;

import edu.wpi.first.math.controller.SimpleMotorFeedforward;
import yams.gearing.GearBox;
import yams.gearing.MechanismGearing;
import yams.mechanisms.config.FlyWheelConfig;
import yams.motorcontrollers.SmartMotorControllerConfig;
import yams.motorcontrollers.SmartMotorControllerConfig.ControlMode;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;
import frc.robot.subsystems.LauncherSubsystem;

public class Configs {
    public static final class LauncherSubsystemConfig {
        public static final SmartMotorControllerConfig launcherYamsConfig = new SmartMotorControllerConfig();
        public static final FlyWheelConfig launcherFWConfig = new FlyWheelConfig();
        
        public static final SparkFlexConfig launcherConfig = new SparkFlexConfig();
        public static final SparkMaxConfig indexerConfig = new SparkMaxConfig();
        public static final SparkMaxConfig elevatorConfig = new SparkMaxConfig();
        public static final SparkMaxConfig intakeConfig = new SparkMaxConfig();

        static {
            launcherYamsConfig
                // Feedback Constants (PID Constants)
                .withControlMode(ControlMode.CLOSED_LOOP)
                .withClosedLoopController(0.00016541, 0, 0) 
                .withSimClosedLoopController(0.00016541, 0, 0)
                .withIdleMode(MotorMode.COAST)
               // Gearing from the motor rotor to final shaft.
                // In this example GearBox.fromReductionStages(3,4) is the same as GearBox. fromStages("3:1","4:1") which corresponds to the gearbox attached to your motor.
                // You could also use .withGearing(12) which does the same thing.
                // Motor properties to prevent over currenting.
                .withGearing(1)
                // Telemetry name and verbosity level
                .withTelemetry("LauncherMotor", TelemetryVerbosity.HIGH)
                .withStatorCurrentLimit(Amps.of(40))   
                .withMotorInverted(false)
                .withFeedforward(new SimpleMotorFeedforward(0.27937, 0.089836, 0.014557))
                .withSimFeedforward(new SimpleMotorFeedforward(0.27937, 0.089836, 0.014557))
                //.withSubsystem(LauncherSubsystem.getInstance())
            ;

            launcherFWConfig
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

            launcherConfig
                .idleMode(IdleMode.kCoast)
                .inverted(false)
                .smartCurrentLimit(40);
            launcherConfig.closedLoop
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                //.pidf(0.5, 0, 0, 0)
                .outputRange(0, 1)
                .positionWrappingEnabled(false)
                .feedForward
                    .kV(.4/2660);

            indexerConfig
                .idleMode(IdleMode.kBrake)
                .inverted(false)
                .smartCurrentLimit(40);
            indexerConfig.closedLoop
                .p(0)
                .i(0)
                .d(0)
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .outputRange(-1, 1)
                .feedForward
                    .kV(.6/3000);
                
            elevatorConfig
                .idleMode(IdleMode.kBrake)
                .inverted(false)
                .smartCurrentLimit(40);
            elevatorConfig.closedLoop
                //.pidf(1, 0, 0, 0)
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .outputRange(-1, 1)
                .feedForward
                    .kV(.6/3000);;
          
            intakeConfig
                .idleMode(IdleMode.kBrake)
                .inverted(true)
                .smartCurrentLimit(40);
            intakeConfig.closedLoop
                //.pidf(1, 0, 0, 0)
                .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
                .outputRange(-1, 1);
        }
    }
}
