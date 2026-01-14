// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Degrees;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TurretConstants;

public class twoEncoderTurret extends SubsystemBase {
  /** Creates a new twoEncoderTurret. */

    private final double motorGearTeeth = 30.0;
    private final double secondaryGearTeeth = 32.0;
    private final double turretGearTeeth = 210.0;

    private final double kEncoderGearing = motorGearTeeth/secondaryGearTeeth; // 30/32 = 0.9375

    private final double kTurretReduction = turretGearTeeth/motorGearTeeth; // 210/30 = 7

    private CANcoder encoder30T;
    private CANcoder encoder32T;

    private TalonFX turretMotor;

          private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0);


  public twoEncoderTurret() {
    encoder30T = new CANcoder(2);
        encoder32T = new CANcoder(3);
    turretMotor = new TalonFX(1);

            turretMotor.getConfigurator().apply(TurretConstants.turretConfigs);
        
        encoder30T.getConfigurator().apply(
            new CANcoderConfiguration()
            .withMagnetSensor(
                new MagnetSensorConfigs()
                .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)));

        encoder32T.getConfigurator().apply(
            new CANcoderConfiguration()
            .withMagnetSensor(
                new MagnetSensorConfigs()
                .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)));

  }

  private Angle getAbsoluteTurretPosition() {

    double e30 = encoder30T.getAbsolutePosition().getValue().in(Units.Rotations);
    double e32 = encoder32T.getAbsolutePosition().getValue().in(Units.Rotations);

    double predicted32 = e30 * kEncoderGearing;

    double diff = e32 - predicted32;
    
    diff = MathUtil.inputModulus(diff, -0.5,0.5);

    long fullRotations = Math.round(diff / (kEncoderGearing - 1));

    double motorRotations = e30 + fullRotations;

    double turretRotations = motorRotations / kTurretReduction;

    return Units.Degrees.of(turretRotations * 360);

  }

// private  void setTargetAngleDeg(double desiredDeg) {

//         double targetAngleDeg = optimizeAndClampAngle(desiredDeg);
//         turretMotor.setControl(motionMagicRequest.withPosition(turretDegToMotorRotations(targetAngleDeg)));

//     }

// private double turretDegToMotorRotations

// private double optimizeAndClampAngle(double desiredDeg) {
//     double current = getTurretAngleDeg();

//     // Step 1: find naive shortest path
//     double delta = desiredDeg - current;
    
//     // Adjust delta to [-180, 180] so it rotates the short way
//     while (delta > 180) delta -= 360;
//     while (delta < -180) delta += 360;

//     double candidate = current + delta;

//     // Step 2: enforce ±540° physical limits
//     if (candidate > TurretConstants.MAX_DEGREES) {
//         // Forward path would exceed max -> flip backward
//         candidate -= 360;
//     } else if (candidate < TurretConstants.MIN_DEGREES) {
//         // Backward path would exceed min -> flip forward
//         candidate += 360;
//     }

//     // Final clamp just in case
//     candidate = Math.max(TurretConstants.MIN_DEGREES, Math.min(TurretConstants.MAX_DEGREES, candidate));

//     return candidate;
// }


//     // /* ---------------- Field Lock / Gyro Compensation ---------------- */
//     // public void lockToField(Rotation2d robotHeading, Rotation2d targetHeading) {
//     //     setTargetAngleDeg(targetHeading.minus(robotHeading).getDegrees());
//     // }

//     public boolean hasDriftedTooMuch(double toleranceDeg) {
//     double motorAngleRad = Units.degreesToRadians(getTurretAngleDeg());
//     double absAngleRad   = Units.degreesToRadians(getScaledAbsoluteDegrees());

//     double errorRad = MathUtil.angleModulus(motorAngleRad - absAngleRad);
//         return Math.abs(Units.radiansToDegrees(errorRad)) > toleranceDeg;
//     }

  @Override
  public void periodic() {
    double currentAngle = getAbsoluteTurretPosition().in(Degrees);
    SmartDashboard.putNumber("Turret Angle", currentAngle);
  }
}
