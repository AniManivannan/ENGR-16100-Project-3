import threading
import time
import matplotlib as plt

class Logger:

    def __init__(self, leftMotor, rightMotor, odometry, interval = 0.05):

        self.lMotor = leftMotor
        self.rMotor = rightMotor
        self.odom = odometry

        self.time = []
        self.zAngle = []
        self.lError = []
        self.rError = []
        self.lPower = []
        self.rPower = []

        self.running = False
        self.thread = None
        self.interval = interval

    def updateValues(self):
        self.zAngle.append(self.odom.returnRotation("z"))
        self.lError.append(self.lMotor.getError())
        self.rError.append(self.rMotor.getError())
        self.lPower.append(self.lMotor.getPower())
        self.rPower.append(self.rMotor.getPower())

    def runLogging(self):
        try:
            startTime = time.time()
            while self.running:
                loopStart = time.monotonic()
                self.updateValues()
                self.time.append(time.time() - startTime)
                timeElapsed = time.monotonic() - loopStart
                time.sleep(max(0.0, self.interval - timeElapsed))
        except IOError:
                    print("Error something is wrong")    

    def start(self):
        if self.running:
            return  
        self.running = True

        self.thread = threading.Thread(target = self.runLogging, daemon = True, name = "Robot Log")
        self.thread.start()

    def stop(self):
        self.running = False

        if self.thread is not None:
            if self.thread is not threading.current_thread():
                self.thread.join()

        