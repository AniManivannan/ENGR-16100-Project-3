import math
import threading
import time
from basehat import LineFinder

class RouteGenerator:

    def __init__(self, leftMotor, rightMotor, tSpeed, tuSpeed, routeType = "poc1", flp = 24, frp = 22, bp = 26, interval = 0.005):

        self.frontLeftSensor = LineFinder(flp)
        self.frontRightSensor = LineFinder(frp)
        self.backSensor = LineFinder(bp)

        self.sensorValues = [self.frontLeftSensor.value, self.frontRightSensor.value, self.backSensor.value]

        self.targetSpeed = tSpeed
        self.turnSpeed = tuSpeed

        self.rt = routeType
        self.running = False

        self.lMotor = leftMotor
        self.rMotor = rightMotor

        self.leftForwardDirection = self.lMotor.direction
        self.rightForwardDirection = self.rMotor.direction
        # Threading presets
        self.running = False
        self.thread = None
        self.interval = interval
        self.waitTime = 0.

    def runRoute(self):
        try:
            if(self.rt == "poc1"):
                while self.running:
                    loopStart = time.monotonic()
                    self.updateSensorValues()
                    print(self.sensorValues)
                    match self.sensorValues:
                        case [0,0,0]:
                            self.driveForward(self.targetSpeed)
                        case [0,0,1]:
                            self.driveForward(self.targetSpeed)
                        case [1,1,0]:
                            self.driveForward(self.targetSpeed)
                        case [1,0,0]:
                            self.rotate(self.turnSpeed, -1)
                            #self.lMotor.setTargetSpeed(15)
                            #self.rMotor.setTargetSpeed(15)
                            #time.sleep(self.waitTime)
                            #self.driveForward(self.targetSpeed)
                        case [0,1,0]:
                            self.rotate(self.turnSpeed, 1)
                            #self.lMotor.setTargetSpeed(15)
                            #self.rMotor.setTargetSpeed(15)
                            #time.sleep(self.waitTime)
                            #self.driveForward(self.targetSpeed)
                        case [1,0,1]:
                            self.rotate(self.turnSpeed, -1)
                            #self.lMotor.setTargetSpeed(15)
                            #self.rMotor.setTargetSpeed(15)
                            #time.sleep(self.waitTime)
                            #self.driveForward(self.targetSpeed)
                        case [0,1,1]:
                            self.rotate(self.turnSpeed, 1)
                            #self.lMotor.setTargetSpeed(15)
                            #self.rMotor.setTargetSpeed(15)
                            #time.sleep(self.waitTime)
                            #self.driveForward(self.targetSpeed)
                        case [1,1,1]:
                            self.driveForward(self.targetSpeed)
                        case _:
                            print("No line found")
                            self.stopMotors()
                    timeElapsed = time.monotonic() - loopStart
                    time.sleep(max(0.0, self.interval - timeElapsed))
            if(self.rt == "poc2"):
                loopStart = time.monotonic()
                self.updateSensorValues()
                print(self.sensorValues)
                    









                timeElapsed = time.monotonic() - loopStart
                time.sleep(max(0.0, self.interval - timeElapsed))

        except IOError:
            print("Error something is wrong")
        finally:
            self.stopMotors()
    
    def setTargSpeed(self, tspeed):
        self.lmotor.setTargetSpeed(tspeed)
        self.rmotor.setTargetSpeed(tspeed)

    def driveForward(self, tSpeed):
        self.lMotor.setDirection(self.leftForwardDirection)
        self.rMotor.setDirection(self.rightForwardDirection)

        self.lMotor.setTargetSpeed(tSpeed)
        self.rMotor.setTargetSpeed(tSpeed)

    def rotate(self, tSpeed, direction):
        
        if(direction == -1):
            self.lMotor.setDirection(self.leftForwardDirection * direction)
            self.rMotor.setDirection(self.rightForwardDirection * -direction)

            self.lMotor.setTargetSpeed(tSpeed * 0.85)
            self.rMotor.setTargetSpeed(tSpeed)
        else:
            self.lMotor.setDirection(self.leftForwardDirection * direction)
            self.rMotor.setDirection(self.rightForwardDirection * -direction)

            self.lMotor.setTargetSpeed(tSpeed)
            self.rMotor.setTargetSpeed(tSpeed * 0.85)
            

    def stopMotors(self):
        self.lMotor.setTargetSpeed(0)
        self.rMotor.setTargetSpeed(0)

    def updateSensorValues(self, samples=10):
        leftTotal = 0
        rightTotal = 0
        backTotal = 0

        for i in range(samples):
            leftTotal += self.frontLeftSensor.value
            rightTotal += self.frontRightSensor.value
            backTotal += self.backSensor.value

            time.sleep(0.005)

        leftAverage = leftTotal / samples
        rightAverage = rightTotal / samples
        backAverage = backTotal / samples

        self.sensorValues[0] = 1 if leftAverage >= 0.5 else 0
        self.sensorValues[1] = 1 if rightAverage >= 0.5 else 0
        self.sensorValues[2] = 1 if backAverage >= 0.5 else 0

    #Start the routing
    def start(self):
        if self.running:
            return
        self.running = True

        self.thread = threading.Thread(target = self.runRoute, daemon = True, name = "Route Generator")
        self.thread.start()

        # Stop running the motor controller and stop the motor
    def stop(self):
        self.running = False

        if self.thread is not None:
            if self.thread is not threading.current_thread():
                self.thread.join()
                self.stopMotors()

    # Stop and close out the motor
    def close(self):
        self.stop()
        self.stopMotors()