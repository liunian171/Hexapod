---
name: "hexapod-dev"
description: "Hexapod robot gait control system development. Invoke when working with PlatformIO/Arduino/PCA9685 hexapod project to compile, upload, test, modify phases, or debug."
---

# Hexapod Robot Gait Control System - Development Skill

## Project Overview

This is a 4-layer hexapod robot gait control system based on Arduino Uno + PCA9685 servo driver:

| Layer | Responsibility | Key Files |
|:---|:---|:---|
| Driver | PWM signal, servo control | `pca9685.h/cpp` |
| Package (LegGroup) | Angle splitting, smooth motion | `new_leggroup.h/cpp` |
| Control (Phase) | Phase lifecycle management | `phase.h/cpp`, `phasemap.h` |
| Structure | Timing coordination (TBD) | `command_layer.h/cpp` (not yet) |

## File Structure

```
include/
├── pca9685.h           # PCA9685 driver
├── new_leggroup.h      # LegGroup: angle splitting algorithm
├── phase.h             # Phase state machine
├── phasemap.h          # Phase mapping table (angle/duration config)
└── lu9685.h            # Deprecated (not used now)
src/
├── main.cpp            # Test entry point
├── pca9685.cpp
├── new_leggroup.cpp
├── phase.cpp
└── lu9685.cpp          # Deprecated
```

## Hardware Config

- **MCU**: Arduino Uno (ATmega328P, 16MHz, 2KB RAM, 32KB Flash)
- **Driver**: PCA9685 @ 0x41 (I2C)
- **Channels**: 16 total, 9 used (CH0-2=MotorA, CH3-5=MotorB, CH6-8=MotorC, CH9-15=reserved)
- **Servo range**: 0-180, 50Hz PWM

### platformio.ini
```ini
[env:uno]
platform = atmelavr
board = uno
framework = arduino
lib_deps = adafruit/Adafruit PWM Servo Driver Library@^3.0.3
```

## Common Commands

### Compile
```
platformio run
```

### Upload to board
```
platformio run --target upload
```

### Serial monitor (9600 baud)
```
platformio device monitor
```

### Regenerate compile_commands.json (for clangd)
```
platformio run -t compiledb
```

### Clean build
```
platformio run --target clean
```

## Code Conventions

- **Language**: No comments in code unless explicitly asked
- **Naming**: snake_case for functions, PascalCase for classes, UPPER for macros/enums
- **Types**: `uint8_t` for angles (0-180), `uint16_t` for durations (ms)
- **State machine**: Each layer has its own enum-based state machine
- **Non-blocking**: All send/execute functions are non-blocking, designed to be called in `loop()`

## Architecture Details

### Core Algorithm (angle splitting)
```
step_counts = ceil(phase_time / TIME_INTERVAL)       // total steps
step_angle = (target - origin) / (step_counts - 1)   // per step increment
remained = (target - origin) - step_angle * (step_counts - 1)  // remainder
```

### LegGroup State Machine
```
IDLE(0) → RECEIVING(3) → IDLE(0) → PROCESSING(2) → IDLE(0) → MOVING(1) → IDLE(0)
```

### Phase State Machine
```
IDLE(0) → RECEIVE_READY → RECEIVING → PROCESS_READY(3) → PROCESSING(4) 
→ SEND_READY(5) → SENDING(6) → SON_PHASE_FINISH(7) 
→ PROCESS_READY(3) (loop if more sub-phases) → PHASE_FINISH(8) → IDLE(0)
```

### Channel Layout (phasemap.h)
```
CH0-2:  MotorA (hip joint)
CH3-5:  MotorB (knee joint)
CH6-8:  MotorC (ankle joint)
CH9-15: Reserved (set to 90)
```

### Phase Data (phasemap.h)
```
SWING_PHASE (leg in air):
  Lift:      A=90, B=72, C=180 (500ms)
  Translate: A=108, B=72, C=180 (500ms)
SUPPORT_PHASE (leg on ground):
  Land:      A=108, B=90, C=180 (500ms)
  Drive:     A=90, B=90, C=180 (500ms)
```

## Testing Workflow

### Step 1: Modify test parameters in `phasemap.h`
Edit angle arrays and duration values in `phasemap.h` for desired motion.

### Step 2: Update `main.cpp` test entry
Choose which phase to test (swing/support), ensure `receving()` is called once.

### Step 3: Compile and upload
```bash
platformio run --target upload
```

### Step 4: Monitor serial output
```bash
platformio device monitor
```
Serial format (300ms interval):
```
P=[PhaseState] L=[LegState] S=[SendState] I=[subIdx/count] C=[step/total]
```

### Step 5: Verify motion
- Check all 9 servos move correctly
- Verify smooth motion (each step angle is small enough)
- Check serial log for state transitions

## Common Issues

1. **"phase.h file not found"**: Check if include path uses correct filename (spaces matter)
2. **Only one sub-phase executes**: Check `current_send_state` in `send_data()` — intermediate steps should set `SENDING`, only last step sets `SEND_OK`
3. **No motion observed**: Check PCA9685 address (0x41), I2C connections, verify `pca.begin()` is called
4. **step_counts too small**: Increase `phase_time` or decrease `TIME_INTERVAL` for smoother motion
5. **Servo not reaching target**: Check `remained_angle` calculation for non-divisible angles
