// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class Turret extends SubsystemBase {
  private TalonFX turret_motor = new TalonFX(21);
  private CANcoder turret_encoder = new CANcoder(31);
  private double Tx;
  private double Ty;
  private boolean Tv;
  private TurretState cTurretState = TurretState.IDLE;
  private PIDController controller = new PIDController(0, 0, 0);

  double limelightMountAngleDegrees = 41;
  double limelightLensHeightInches = 25;
  double goalHeightInches = 15; // find acctual height

  public enum TurretState {
    LOCKING_TARGET, SPIN, FIND_TARGET, IDLE;
  }

  /** Creates a new Furret. */
  public Turret() {
  }

  @Override
  public void periodic() {
    Tv = LimelightHelpers.getTV("limelight");
    Tx = LimelightHelpers.getTX("limelight");
    Ty = LimelightHelpers.getTY("limelight");

    if (cTurretState == TurretState.SPIN) {
      startMotor(0.1);
    } else if (cTurretState == TurretState.FIND_TARGET) {
      if (!targetAvailable()) {
        startMotor(0.01);
      } else {
        stopMotor();
        controller.setSetpoint(targetAngle());
        startMotor(controller.calculate(getAngle()));
        if (controller.atSetpoint()) {
          GoToState(TurretState.IDLE);
        }
      }

    }
  }

  public void startMotor(double speed) {
    turret_motor.set(speed);
  }

  public void stopMotor() {
    turret_motor.stopMotor();
  }

  public double getAngle() {
    return turret_encoder.getPosition().getValueAsDouble();
  }

  private double getDistance() {
    double angleToGoalDegrees = limelightMountAngleDegrees + Ty;
    double angleToGoalRadians = angleToGoalDegrees * (3.14159 / 180.0);

    // calculate distance
    double distanceLLInches = (goalHeightInches - limelightLensHeightInches) / Math.tan(angleToGoalRadians);
    return distanceLLInches;
  }

  private double targetAngle() {
    double distance = getDistance();
    double numerator = (-1 + Math.sin(Tx * distance)); // need to find
    double denominator = (2 + Math.cos(Tx) * distance);
    double angle = Math.atan2(numerator, denominator);
    return angle;
  }

  public boolean targetAvailable() {
    return Tv;
  }

  public void GoToState(TurretState targetstate) {
    cTurretState = targetstate;
  }

}
