import time
import threading
from buildhat import Motor
from buildhat import ForceSensor


class RampController:

    def __init__(self, rampMotor, routeGenerator,odometry, interval=0.05, hallEffect = 0):

        self.rMotor = Motor(rampMotor)
        self.rgen = routeGenerator
        self.odom = odometry

        self.running = False
        self.thread = None
        self.interval = interval

        self.startTime = None
        self.rampActivated = False

        self.hallEffect = ForceSensor(hallEffect)
        
    def runRampController(self):
        try:
            while self.running:

                loopStart = time.monotonic()

                elapsedTime = time.monotonic() - self.startTime
                
                if(self.hallEffect.get_force() == 1):
                    self.rampMotor.run_for_degrees(45)
                    time.sleep(0.2)
                    self.rampMotor.run_for_degrees(-45)

                if elapsedTime >= 4 and not self.rampActivated:

                    print("Rotating ramp")

                    #self.rgen.stopMotors()

                    #self.rMotor.run_to_position(180)

                    self.rampActivated = True

                print(self.odom.returnPosition("x"))

                timeElapsed = time.monotonic() - loopStart
                time.sleep(max(0.0, self.interval - timeElapsed))

        except IOError:
            print("Error something is wrong")

    def start(self):
        if self.running:
            return

        self.running = True
        self.startTime = time.monotonic()
        self.rampActivated = False

        self.thread = threading.Thread(
            target=self.runRampController,
            daemon=True,
            name="Ramp Controller"
        )

        self.thread.start()

    def stop(self):
        self.running = False

        if self.thread is not None:
            if self.thread is not threading.current_thread():
                self.thread.join()