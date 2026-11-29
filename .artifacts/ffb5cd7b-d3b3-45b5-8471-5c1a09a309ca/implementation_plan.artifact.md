# Implementation Plan - Add Adjustable Intake Class & Testing OpMode

Create a new subsystem/sensor class that integrates the pollen sensor logic with the adjustable intake servo control, and provide a corresponding testing OpMode.

## User Review Required

> [!IMPORTANT]
> The new class `four_pollen_adjustable` (or `AdjustablePollen`) combines the pollen sensor detection logic from `four_pollen` with position adjustment for the `adjustableintake` servo.
> Please review the hardware naming and default control mappings.

## Open Questions

1. **Class Naming & Location**: Should the new class be named `four_pollen_adjustable` in `sensors` package (matching `four_pollen.java`), or `AdjustablePollen` in `org.firstinspires.ftc.teamcode.subsytems`?
2. **Adjustable Intake Movement**: Should the adjustable intake servo position be stepped incrementally (e.g., using bumpers/dpad) or toggled between preset ON/OFF positions?

## Proposed Changes

### Subsystem / Sensor Layer

#### [NEW] [four_pollen_adjustable.java](file:///Users/krishiv/StudioProjects/BioBuzz-2026-2027/TeamCode/src/main/java/sensors/four_pollen_adjustable.java)
- Create new class `four_pollen_adjustable` in package `sensors`.
- Include hardware mapping for:
  - `DigitalChannel pollenSensor` ("pollenSensor")
  - `DcMotor intakeMotor` ("intakeMotor")
  - `Servo intakeServo` ("intakeServo")
  - `Servo adjustableIntake` ("adjustableintake")
- Implement adjustable intake positioning logic (step up/down or set position) alongside pollen sensor timing and auto-intake logic.
- Expose getter and telemetry helper methods (`isPollenAtSensor()`, `isFull()`, `getAdjustablePosition()`, etc.).

---

### OpMode / Testing Layer

#### [NEW] [TestFourPollenAdjustable.java](file:///Users/krishiv/StudioProjects/BioBuzz-2026-2027/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/testing/TestFourPollenAdjustable.java)
- Create TeleOp testing OpMode `@TeleOp(name = "Test Four Pollen Adjustable", group = "Test")`.
- Instantiate `four_pollen_adjustable` in `init()`.
- Map driver gamepad inputs to trigger intake, adjust servo position, clear full state, and view telemetry data in real-time.

---

#### [MODIFY] [TestFourPollen.java](file:///Users/krishiv/StudioProjects/BioBuzz-2026-2027/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/testing/TestFourPollenAdjustable.java)
- Ensure existing `TestFourPollen.java` is kept clean or updated appropriately to test standard `four_pollen`.

## Verification Plan

### Automated Tests
- Run Gradle build task to ensure no compilation issues:
  `gradle_build(":TeamCode:assembleDebug")`

### Manual Verification
- Deploy to robot and test `Test Four Pollen Adjustable` OpMode.
- Verify telemetry output for `pollenSensor` state and `adjustableintake` servo position.
