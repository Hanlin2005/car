#include <Arduino_RouterBridge.h>
#include <Wire.h>
#include <SparkFun_BNO080_Arduino_Library.h>

BNO080 imu;

void setup() {
  Bridge.begin();
  Monitor.begin();
  delay(1000);
  Wire.begin();

  if (!imu.begin(0x4A, Wire)) {
    while (true) {
      Monitor.println("SparkFun driver: BNO085 initialization failed");
      delay(2000);
    }
  }

  Monitor.println("BNO085 found");
  imu.enableGameRotationVector(50);  // One report every 50 ms
}

void loop() {
  if (imu.dataAvailable()) {
    Monitor.print("w: ");
    Monitor.print(imu.getQuatReal(), 4);
    Monitor.print("  x: ");
    Monitor.print(imu.getQuatI(), 4);
    Monitor.print("  y: ");
    Monitor.print(imu.getQuatJ(), 4);
    Monitor.print("  z: ");
    Monitor.println(imu.getQuatK(), 4);
  }

  delay(5);
}
