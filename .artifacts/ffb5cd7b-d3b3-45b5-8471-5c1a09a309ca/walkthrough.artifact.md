# Walkthrough - Constant Pollen Detection with 0.3s Timer & Intake Toggle

Updated [`TestFourPollenAdjustable.java`](file:///Users/krishiv/StudioProjects/BioBuzz-2026-2027/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/testing/TestFourPollenAdjustable.java) and [`four_pollen_adjustable.java`](file:///Users/krishiv/StudioProjects/BioBuzz-2026-2027/TeamCode/src/main/java/sensors/four_pollen_adjustable.java) to support single-button toggling of active detection, continuous >0.3s pollen detection before moving the adjustable intake servo, and an intake motor toggle for testing while intake is running.

## Changes Made

### Sensors Subsystem Layer

#### [four_pollen_adjustable.java](file:///Users/krishiv/StudioProjects/BioBuzz-2026-2027/TeamCode/src/main/java/sensors/four_pollen_adjustable.java)
- Added `ElapsedTime` timer to track continuous detection duration when pollen is seen at the sensor.
- When `update(activeDetectionEnabled)` is enabled and pollen is continuously detected for **> 0.3 seconds** (indicating 4 pollen balls loaded), it automatically moves the adjustable intake servo (`adjustUp()`).
- Added optional intake motor support (`runIntakeMotor()`, `stopIntakeMotor()`) for testing.
- Added telemetry state helpers (`getDetectionTimeSeconds()`, `isFourPollenDetected()`, `resetDetection()`).

---

### OpMode Testing Layer

#### [TestFourPollenAdjustable.java](file:///Users/krishiv/StudioProjects/BioBuzz-2026-2027/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/testing/TestFourPollenAdjustable.java)
- **Controls**:
  - `gamepad1.a`: Toggle constant pollen detection mode ON/OFF.
  - `gamepad1.b`: Toggle intake motor ON/OFF for active testing.
  - `gamepad1.rightBumper` / `gamepad1.leftBumper`: Manual adjustable intake servo step adjustment.
  - `gamepad1.y` / `gamepad1.x`: Manual main intake servo raise/lower.
- **Telemetry Feedback**:
  - Constant detection mode state (`ACTIVE` / `OFF`)
  - Intake motor status (`RUNNING` / `STOPPED`)
  - Pollen sensor reading (`POLLEN DETECTED` / `CLEAR`)
  - Live continuous detection timer (`0.00s / 0.30s`)
  - 4 Pollen Detected flag (`YES (SERVO MOVED)` / `NO`)
  - Live adjustable servo position

## Verification Results

### Automated Build Verification
- Executed `:TeamCode:assembleDebug` via Gradle: **BUILD SUCCESSFUL**.
