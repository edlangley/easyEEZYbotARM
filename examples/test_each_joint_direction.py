# Check the servo setup by moving each joint of the EEZYbotARM in turn fully forwards then fully
# backwards, plot the expected result at each step.
# This allows you to verify that each servo is moving in the correct direction.

# You must have installed the servo's in their reference positions.

# The reference positions for the three servos are as follows:
# - EzzyBot base (q1 -> 0 degrees) : 90 degree servo position is facing directly forwards
# - Main arm (q2 -> 90 degrees): 90 degree servo position is with main arm perpendicular (at 90 degrees to) base
# - Horarm (q3 -> -135): 90 degree servo poisition is with horarm servo link at 45 degrees to base

# Import EEZYbotARM library
from easyEEZYbotARM.kinematic_model import EEZYbotARM_Mk2
from easyEEZYbotARM.serial_communication import arduinoController


def move_and_plot(robot, arduino, q1, q2, q3, ee_angle=10):
    """Updates robot state, moves physical arm, and plots the result."""
    print(f"Moving to q1={q1}, q2={q2}, q3={q3}")
    robot.updateJointAngles(q1=q1, q2=q2, q3=q3)
    servo_angles = robot.map_kinematicsToServoAngles()
    msg = arduino.composeMessage(servoAngle_q1=servo_angles[0],
                                 servoAngle_q2=servo_angles[1],
                                 servoAngle_q3=servo_angles[2],
                                 servoAngle_EE=ee_angle)
    arduino.communicate(data=msg)
    robot.plot()


# Insert your Arduino serial port here to initialise the arduino controller
myArduino = arduinoController(port="/dev/ttyACM0")
myArduino.openSerialPort()

q1_home = 0
q2_home = 90
q3_home = -130

# Initialise kinematic model with initial joint angles (home position)
robotArm = EEZYbotARM_Mk2(
    initial_q1=q1_home, initial_q2=q2_home, initial_q3=q3_home)

# --- Go to Home Position ---
print('Moving to Home position')
move_and_plot(robotArm, myArduino, q1_home, q2_home, q3_home)


# --- Test Base (q1) ---
# Base fully right
print('\nBase fully right')
move_and_plot(robotArm, myArduino, robotArm.q1_min, q2_home, q3_home)

# Base fully left
print('\nBase fully left')
move_and_plot(robotArm, myArduino, robotArm.q1_max, q2_home, q3_home)

# Return to home
print('\nReturning to Home position')
move_and_plot(robotArm, myArduino, q1_home, q2_home, q3_home)


# --- Test Main Arm (q2) ---
# Main arm fully back
print('\nMain arm fully back')
# For q2 max, q3 can stay at home
move_and_plot(robotArm, myArduino, q1_home, robotArm.q2_max, q3_home)

# Main arm fully forward
print('\nMain arm fully forward')
# When q2 is at its minimum, q3 has a restricted range. We must move to a valid q3.
q3_min_for_q2_min, _ = robotArm.q3CalcLimits(q2=robotArm.q2_min)
move_and_plot(robotArm, myArduino, q1_home, robotArm.q2_min, q3_min_for_q2_min)

# Return to home
print('\nReturning to Home position')
move_and_plot(robotArm, myArduino, q1_home, q2_home, q3_home)


# --- Test Horarm (q3) ---
# Calculate q3 limits for home q2 position
q3_min_for_q2_home, q3_max_for_q2_home = robotArm.q3CalcLimits(q2=q2_home)

# Horarm fully up
print('\nHorarm fully up')
move_and_plot(robotArm, myArduino, q1_home, q2_home, q3_max_for_q2_home)

# Horarm fully down
print('\nHorarm fully down')
move_and_plot(robotArm, myArduino, q1_home, q2_home, q3_min_for_q2_home)

# Return to home
print('\nReturning to Home position')
move_and_plot(robotArm, myArduino, q1_home, q2_home, q3_home)

# Close the serial port
myArduino.closeSerialPort()
