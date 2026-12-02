
import Phidget22
import csv
import threading
import time
from datetime import datetime

# Data storage
data = []
data_lock = threading.Lock()

latest_acceleration = [0.0, 0.0, 0.0]
latest_heading = 0.0


def onAccelerationChange(ch, acceleration, timestamp):
    global latest_acceleration

    with data_lock:
        latest_acceleration = acceleration

        data.append([
            timestamp,
            latest_heading,
            acceleration[0],
            acceleration[1]
        ])


def onAngularRateUpdate(ch, angularRate, timestamp):
    pass


def onAlgorithmData(ch, quaternion, timestamp):
    global latest_heading

    eulerAngles = ch.getEulerAngles()

    with data_lock:
        latest_heading = eulerAngles.heading


def main():

    accelerometer0 = Phidget22.Accelerometer()
    gyroscope0 = Phidget22.Gyroscope()
    spatial0 = Phidget22.Spatial()

    accelerometer0.setOnAccelerationChangeHandler(
        onAccelerationChange
    )

    gyroscope0.setOnAngularRateUpdateHandler(
        onAngularRateUpdate
    )

    spatial0.setOnAlgorithmDataHandler(
        onAlgorithmData
    )

    accelerometer0.openWaitForAttachment(
        Phidget22.Phidget.DEFAULT_TIMEOUT
    )

    gyroscope0.openWaitForAttachment(
        Phidget22.Phidget.DEFAULT_TIMEOUT
    )

    spatial0.openWaitForAttachment(
        Phidget22.Phidget.DEFAULT_TIMEOUT
    )

    spatial0.setHeatingEnabled(True)

    print("Logging started...")
    print("Press Enter to stop logging.")

    try:
        input()
    except KeyboardInterrupt:
        pass

    finally:
        accelerometer0.close()
        gyroscope0.close()
        spatial0.close()

    # Save CSV
    filename = datetime.now().strftime(
        "Phidget_Log_%Y%m%d_%H%M%S.csv"
    )

    with open(filename, "w", newline="") as file:
        writer = csv.writer(file)

        writer.writerow([
            "Timestamp",
            "Heading",
            "Acceleration x",
            "Acceleration y"
        ])

        with data_lock:
            writer.writerows(data)

    print(f"\nLogging stopped.")
    print(f"Saved {len(data)} measurements to {filename}")


if __name__ == "__main__":
    main()
