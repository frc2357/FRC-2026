# Coding Standards

These are the rules for writing robot code on 2357. Follow them so anyone on the team can open any file and understand it.

Our robot code uses **WPILib 2027** with **OpModes** and **Commands v3**. Code or examples written for Commands v2 (`Subsystem`, `RobotContainer`, `CommandBase`) won't work here.

Each rule has a ✅ example to copy and a ❌ example to avoid.

## 1. Project Structure

### Words we use

- **Mechanism**: one moving part of the robot with a single job, such as the intake roller or the intake pivot. It owns that part's hardware and the commands that run it.
- **Composite Mechanism**: a group of mechanisms that work together, such as a shooter made of a flywheel and a hood.
- **Super Mechanism**: the one top-level mechanism that holds every other mechanism, drivetrain included.
- **OpMode**: one robot program the drive team picks on the Driver Station (teleop, autonomous, or utility).

We never say "subsystem". That's the old Commands v2 word.

### A mechanism is one moving part

If a part has two motors that move independently, it's two mechanisms.

```java
// ✅ Two mechanisms
public class IntakeRoller implements Mechanism { ... }
public class IntakePivot implements Mechanism { ... }

// ❌ One "intake" that rolls AND pivots
public class Intake implements Mechanism { ... }
```

### Commands live on the mechanism that owns them

Commands are methods on a mechanism that return a `Command`. We don't write separate command classes.

```java
// ✅ In IntakeRoller.java
public Command spinIn() {
  return this.run(coro -> {
    m_motor.setVoltage(IntakeRollerConstants.SPIN_IN_VOLTAGE);
    coro.park();
  }).named("Intake Roller: spin in");
}

// ❌ A separate file for one command
public class SpinIntakeInCommand extends Command { ... }
```

### Commands that use several mechanisms go in a composite mechanism

Any behavior that needs more than one mechanism belongs to the composite mechanism that contains them. Full-robot actions, like scoring, belong to the `SuperMechanism`.

```java
// ✅ In Shooter.java (a composite of Flywheel and Hood)
public Command prepareToShoot(Angle hoodAngle) {
  return this.run(coro -> {
    coro.awaitAll(m_flywheel.spinUp(), m_hood.setAngle(hoodAngle));
  }).named("Shooter: prepare to shoot");
}

// ❌ An OpMode reaching into two mechanisms to build the same behavior every time
coro.awaitAll(robot.superMechanism.flywheel.spinUp(), robot.superMechanism.hood.setAngle(...));
```

### One `SuperMechanism`, created once

- `Robot` has exactly one `public final SuperMechanism`.
- The `SuperMechanism` creates every other mechanism.
- OpModes get to mechanisms only through it.
- Never write `new IntakePivot()` anywhere else.
- Never use `static` fields to share mechanisms.

```java
// ✅ In Robot.java
public final SuperMechanism superMechanism = new SuperMechanism();

// ✅ In an OpMode
robot.superMechanism.intakePivot.moveUp();

// ❌ static fields on Robot
public static IntakePivot intakePivot = new IntakePivot();

// ❌ An OpMode creating its own mechanism
IntakePivot pivot = new IntakePivot();
```

### OpModes

- OpModes live in the `opmodes/` package, one class per OpMode.
- Name them `<Purpose><Kind>`, where the kind is `Teleop`, `Auto`, or `Utility`.
- Make one autonomous OpMode per auto routine.

```java
// ✅
MatchTeleop, TwoPieceAuto, PivotTuningUtility

// ❌
Teleop2, AutoTest, MyOpMode
```

## 2. Naming

| Kind of name                         | Style                     | Example                    |
| ------------------------------------ | ------------------------- | -------------------------- |
| Class                                | PascalCase                | `IntakePivot`              |
| Package                              | all lowercase             | `mechanisms.intakepivot`   |
| Class member variable                | `m_` + camelCase          | `m_leftMotor`              |
| Constant (`static final`)            | ALL_CAPS with underscores | `MAX_ANGLE`                |
| Local variable, parameter, method    | camelCase                 | `targetAngle`, `moveUp()`  |

### `m_` is for class member variables only

```java
// ✅
private final TalonFX m_leftMotor;
double errorRotations = target - current; // local variable: no m_

// ❌
private final TalonFX leftMotor;     // member without m_
private final TalonFX m_left_motor;  // snake_case after m_
double m_error = target - current;   // local variable with m_
```

### Package names are all lowercase

Each mechanism gets its own package. A composite mechanism's parts go in packages under it.

```java
// ✅
first.robot.mechanisms.intake.intakepivot
first.robot.mechanisms.shooter.flywheel

// ❌
first.robot.mechanisms.intake.intakePivot
```

### Command methods are verbs, with no `Command` suffix

- Name a command method after what it does.
- If you're tempted to pass a `boolean` to pick a direction, write two methods instead.

```java
// ✅
public Command moveUp() { ... }
public Command moveDown() { ... }
public Command setAngle(Angle angle) { ... }

// ❌
public Command intakeMove(boolean moveUp) { ... }
public Command moveUpCommand() { ... }
```

### Methods that return `boolean` read as a question

```java
// ✅
public boolean isAtTarget() { ... }
public boolean hasPiece() { ... }

// ❌
public boolean target() { ... }
public boolean pieceCheck() { ... }
```

### Command names follow `"<Mechanism>: <action>"`

The name shows up in the scheduler and the logs. It should tell you which mechanism is running and what it's doing. Never reuse a name for a different command.

```java
// ✅
.named("Intake Pivot: move up")
.named("Arm: go to " + angle.in(Degrees) + " deg")

// ❌
.named("Move intake pivot")
.named("u1")
```

## 3. Units

### Use the Units library for everything

Distances, angles, speeds, times, and voltages are `Measure` types (`Distance`, `Angle`, `LinearVelocity`, `Time`, `Voltage`). Use whatever unit the source gives you (CAD, datasheet, field drawing). The library does the converting.

```java
// ✅
public static final Distance WHEEL_DIAMETER = Inches.of(4);
public static final Angle STOW_ANGLE = Degrees.of(90);

public Command setAngle(Angle angle) { ... }

// ❌
public static final double WHEEL_DIAMETER = 4;  // 4 what?
public Command setAngle(double angle) { ... }   // degrees? rotations?
```

### If you must use a raw `double`, end its name with the full unit word

Sometimes a method only takes a `double`, for example a vendor call. Convert at the last moment with `.in(...)`, and spell out the unit in the name.

```java
// ✅
double positionRotations = m_motor.getPosition().getValueAsDouble();
double targetRotations = angle.in(Rotations);
public static final double MAX_HEIGHT_METERS = 1.2;

// ❌
double pos = m_motor.getPosition().getValueAsDouble();
double posRot = angle.in(Rotations);
double target_r = angle.in(Rotations);
```

## 4. Constants and CAN IDs

### Constants go next to the code they affect

Each mechanism's constants live in a `<Mechanism>Constants` class, in the same package as the mechanism.

```java
// ✅
mechanisms/intake/intakepivot/IntakePivot.java
mechanisms/intake/intakepivot/IntakePivotConstants.java

// ❌ One giant Constants.java for the whole robot
```

### `constants/` is only for values the whole robot shares

If only one mechanism uses a value, it goes in that mechanism's constants. The `constants/` package holds only values used across the robot or that describe the robot or the field:

- `CanIds`: every CAN ID and every CAN bus
- `FieldLocations`: where field elements are
- `ControllerPorts`: which USB port each controller is on

```java
// ✅ In constants/FieldLocations.java
public static final Translation2d SCORING_TARGET = new Translation2d(...);

// ❌ In constants/: a value only the intake pivot uses
public static final Angle INTAKE_PIVOT_STOW_ANGLE = Degrees.of(90);
```

### All CAN wiring lives in `CanIds`

- Declare each CAN bus once, in `CanIds`, with a name that says what's on it.
- Never reuse a CAN ID, even on a different bus.
- Mechanisms use these constants. They never write `new CANBus(...)` or a bare number.

```java
// ✅ In constants/CanIds.java
public static final CANBus DRIVE_BUS = new CANBus(CANPort.CAN_S0);
public static final CANBus MECHANISM_BUS = new CANBus(CANPort.CAN_S1);

public static final int INTAKE_PIVOT_MOTOR = 33;
public static final int LEFT_FLYWHEEL_MOTOR = 29;

// ✅ In IntakePivot.java
private final TalonFX m_motor = new TalonFX(CanIds.INTAKE_PIVOT_MOTOR, CanIds.MECHANISM_BUS);

// ❌
private final TalonFX m_motor = new TalonFX(33, new CANBus(CANPort.CAN_S1));
```

### Tuned values are constants

PID gains, setpoints, and speeds live in `<Mechanism>Constants`.

- You may use a Tunable inside a tuning utility OpMode to find the right number.
- When you're done, copy the final value back into the constants file.
- A value that only exists on the dashboard is lost on the next reboot.

```java
// ✅ In IntakePivotConstants.java
public static final double KP = 24.0;

// ❌ The teleop OpMode reads its gain from a Tunable
```

## 5. Hardware

### Hardware is always `private`

Motors, sensors, and other hardware objects are `private final` member variables, never `static` and never `public`. Other code uses the mechanism's commands and methods instead of touching the hardware directly. That's what stops two commands from fighting over the same motor.

```java
// ✅
private final TalonFX m_motor = new TalonFX(CanIds.INTAKE_PIVOT_MOTOR, CanIds.MECHANISM_BUS);

// ❌
public static final TalonFX m_motor = new TalonFX(...);
```

## 6. Logging

### Mark every mechanism `@Logged`

Put `@Logged` on every mechanism class, and WPILib logs its member variables for you. Write a `Telemetry` call by hand only for a value that isn't already a member variable.

```java
// ✅
@Logged
public class IntakePivot implements Mechanism { ... }
```

### Telemetry keys follow `"<Mechanism>/<value>"`

Get the table once and keep it in a member variable. If the value isn't a `Measure`, put the unit in the key.

```java
// ✅
private final TelemetryTable m_telemetry = Telemetry.getTable("IntakePivot");

m_telemetry.log("errorRotations", errorRotations);

// ❌ A new table every loop and a key with spaces
Telemetry.getTable("Drive").log("left encoder distance inches", distance);
```

### `println` is for temporary debugging only

You can use `System.out.println` while you're figuring out a problem. Remove it before you open a pull request. Don't use `SmartDashboard`, because it's been replaced by the Telemetry API.

## 7. Comments

Keep comments few. A comment should explain **why** the code does something, or **how** a tricky piece of math works. Don't repeat what the code already says. Delete commented-out code instead of merging it, because git keeps the history.

```java
// ✅
// The pivot stalls against the hard stop, so stop once it stops moving
// instead of waiting for a position we can't measure reliably.

// ✅
// Law of cosines: find the elbow angle from the two arm lengths and the target distance.

// ❌
// set the motor to 0
m_motor.setVoltage(0);

// ❌
// m_motor.setVoltage(4); // old value
```

## 8. Before You Open a Pull Request

1. Run `npm run format` from the repo root. CI fails if the Java isn't formatted.
2. Run `./gradlew build` in `robotbase/` and fix any errors.
3. Remove any `println` debugging and commented-out code.