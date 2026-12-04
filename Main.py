import time
import sys
import math
from basehat import Button
from Motor_Controller import MotorController
from Odom import Odometry
from Route_Generator import RouteGenerator
from Ramp_Controller import RampController



# Create a motor controller for each motor
a = MotorController('A', targetSpeed = 0, direction = -1, kp = 0.85, ki = 0.6, kd = 0.003, basePower = 100)
b = MotorController('B', targetSpeed = 0, direction = 1, kp = 0.85, ki = 0.6, kd = 0.003, basePower = 100)

odometry = Odometry(leftMotor = b,rightMotor = a)
odometry.calibrateIMU()

routeGen = RouteGenerator(b,a,15,100,"poc1")

#rampControl = RampController("D", routeGen, odometry)

#MotorController('C', target_speed=360),
#MotorController('D', target_speed=360)

button = Button(5)

buttonState = 1

try:
    # Start all motor controllers

           

    while True:
        # Print corrected wheel speed
        print(f"button state: {buttonState}, button value: {button.value}")
        time.sleep(0.5)
        if button.value == 1:
            #buttonState = 154
            if(buttonState == 1):
                a.start()
                b.start()
                odometry.start()
                #odometry.start()
                routeGen.start()
                #rampControl.start()
                buttonState = 2
            elif(buttonState == 2):
                routeGen.stop()
                odometry.stop()
                a.stop()
                b.stop()
                #rampControl.stop()
                buttonState = 0
        

except KeyboardInterrupt:
    print("Stopping motors")
    routeGen.stop()
    a.stop()
    b.stop()
    odometry.stop()
    #rampControl.stop()
    

finally:
    odometry.close()
    routeGen.close()




