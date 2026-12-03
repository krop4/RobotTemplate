// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class KickerSubsystem extends SubsystemBase {
  /** Creates a new kicker. */
  private static final int MOTOR_ID = 35;
  private static final CANBus CAN_BUS = new CANBus("subsystems");
  private final TalonFX motor = new TalonFX(MOTOR_ID, CAN_BUS);
  
  public KickerSubsystem() {
    
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
  }

  public void setSpeed(double speed){
    motor.set(speed);
  }

  public double getSpeed(){
    return motor.get();
  }

  public void stop(){
    motor.set(0);
  }
}
