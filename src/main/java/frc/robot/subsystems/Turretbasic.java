package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CustomParamsConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.TurretConstants;

public class Turretbasic extends SubsystemBase {

    private final TalonFX turretMotor;      // replace with actual ID
    private final CANcoder absoluteEncoder; // replace with actual ID

    private double lastSetTarget = Double.NaN;

      private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0);


    private double absoluteOffsetDeg = 0.0;    // Set when we zero/homing the turret

    private double targetAngleDeg = 0.0; //motion magic target

    public Turretbasic() {
      turretMotor = new TalonFX(6);
      absoluteEncoder = new CANcoder(7);

        turretMotor.getConfigurator().apply(TurretConstants.turretConfigs);
        
        absoluteEncoder.getConfigurator().apply(
            new CANcoderConfiguration()
            .withMagnetSensor(
                new MagnetSensorConfigs()
                .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)));

        zeroTurretStartup();
    }

    public void zeroTurretStartup() {
        // Call this method when turret is near hall effect / homing sensor
        absoluteOffsetDeg = getRawAbsoluteDegrees();   
        double scaledAbsDeg = getScaledAbsoluteDegrees();
        setMotorPositionFromTurretDeg(scaledAbsDeg);
    }

        public void zeroTurret() {
        // Call this method when turret is near hall effect / homing sensor
        absoluteOffsetDeg = getRawAbsoluteDegrees();   
        double scaledAbsDeg = getScaledAbsoluteDegrees();
        setMotorPositionFromTurretDeg(scaledAbsDeg);

        turretMotor.setNeutralMode(NeutralModeValue.Brake);

    }

    @Override
    public void periodic() {

     //Motion magic control
    // double motorTarget = turretDegToMotorRot(targetAngleDeg);
    // if (motorTarget != lastSetTarget) {
    //     turretMotor.setControl(motionMagicRequest.withPosition(motorTarget));
    //     lastSetTarget = motorTarget;
    // }
}


    private double getRawAbsoluteDegrees() {
        // Raw reading from absolute encoder, 0-360 degrees
        return Units.rotationsToDegrees(absoluteEncoder.getAbsolutePosition().getValueAsDouble());
    }

    private double getScaledAbsoluteDegrees() {
        // Adjust for offset and gear ratio
        double scaled = (getRawAbsoluteDegrees() - absoluteOffsetDeg) / TurretConstants.TOTAL_GEAR_RATIO;
        return scaled;
    }

    public double getTurretAngleDeg() {
        double motorRot = turretMotor.getPosition().getValueAsDouble();
        return (motorRot / TurretConstants.TOTAL_GEAR_RATIO) * 360.0;
    }

    private double turretDegToMotorRot(double turretDeg) {
        // Convert turret degrees to motor rotations
        return (turretDeg / 360.0) * TurretConstants.TOTAL_GEAR_RATIO;
    }

    private void setMotorPositionFromTurretDeg(double turretDeg) {
        turretMotor.setPosition(turretDegToMotorRot(turretDeg));
    }

    public void setTargetAngleDeg(double desiredDeg) {
        targetAngleDeg = optimizeAndClampAngle(desiredDeg);

        turretMotor.setControl(motionMagicRequest.withPosition(turretDegToMotorRot(targetAngleDeg)));
    }

private double optimizeAndClampAngle(double desiredDeg) {
    double current = getTurretAngleDeg();

    // Step 1: find naive shortest path
    double delta = desiredDeg - current;
    
    // Adjust delta to [-180, 180] so it rotates the short way
    while (delta > 180) delta -= 360;
    while (delta < -180) delta += 360;

    double candidate = current + delta;

    // Step 2: enforce ±540° physical limits
    if (candidate > TurretConstants.MAX_DEGREES) {
        // Forward path would exceed max -> flip backward
        candidate -= 360;
    } else if (candidate < TurretConstants.MIN_DEGREES) {
        // Backward path would exceed min -> flip forward
        candidate += 360;
    }

    // Final clamp just in case
    candidate = Math.max(TurretConstants.MIN_DEGREES, Math.min(TurretConstants.MAX_DEGREES, candidate));

    return candidate;
}


    // /* ---------------- Field Lock / Gyro Compensation ---------------- */
    // public void lockToField(Rotation2d robotHeading, Rotation2d targetHeading) {
    //     setTargetAngleDeg(targetHeading.minus(robotHeading).getDegrees());
    // }

    public boolean hasDriftedTooMuch(double toleranceDeg) {
    double motorAngleRad = Units.degreesToRadians(getTurretAngleDeg());
    double absAngleRad   = Units.degreesToRadians(getScaledAbsoluteDegrees());

    double errorRad = MathUtil.angleModulus(motorAngleRad - absAngleRad);
        return Math.abs(Units.radiansToDegrees(errorRad)) > toleranceDeg;
    }
}
