// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import java.util.function.DoubleSupplier;

/**
 * האינדקסר: מנוע אחד שמעביר את הכדורים הלאה אחרי האיסוף.
 * הוא לא יודע כלום על הזרוע - הוא רק מקבל מתח ומסתובב.
 */
public class IndexerSubsystem extends SubsystemBase {

  private static final int MOTOR_ID = 25;
  private static final CANBus CAN_BUS = new CANBus("subsystems"); // אותו CANivore כמו האיסוף

  /** עוצמת העבודה. הכיוון מגיע מבחוץ, לפי הרולרים. */
  public static final double WORK_VOLTS = 8.0;

  private final TalonFX motor = new TalonFX(MOTOR_ID, CAN_BUS);
  private final VoltageOut request = new VoltageOut(0);

  public IndexerSubsystem() {
    TalonFXConfiguration config = new TalonFXConfiguration();
    config.CurrentLimits.StatorCurrentLimit = 40;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    // Coast = ממשיך להסתובב חופשי כשעוצרים
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    // נבדק ברובוט: הכיוון הזה מזיז את הכדורים יחד עם הרולרים
    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    motor.getConfigurator().apply(config);
  }

  @Override
  public void periodic() {
    SmartDashboard.putNumber("Indexer/volts", motor.getMotorVoltage().getValueAsDouble());
  }

  public void setVolts(double volts) {
    motor.setControl(request.withOutput(volts));
  }

  public void setSpeed(double speed){
    motor.set(speed);
  }

  public void stop() {
    setVolts(0);
  }

  /**
   * פקודת ברירת המחדל: עוקב אחרי הרולרים, אבל רק בפליטה.
   * מתח שלילי ברולרים = פליטה, ואז האינדקסר דוחף איתם החוצה.
   * באיסוף (מתח חיובי) ובמנוחה הוא עומד.
   * ככה האינדקסר מסונכרן עם האיסוף בלי שהם יכירו אחד את השני.
   */
  public Command follow(DoubleSupplier rollerVolts) {
    return run(() -> setVolts(rollerVolts.getAsDouble() < 0 ? -WORK_VOLTS : 0));
  }
}
