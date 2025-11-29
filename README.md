# PID Controller Simulator for Playdate

An interactive PID (Proportional-Integral-Derivative) controller learning tool and simulator built for the [Playdate](https://play.date/) handheld gaming console.

## Overview

This application provides a hands-on, visual way to learn and experiment with PID controllers - one of the most widely used control algorithms in engineering. The simulator models a simple power regulation system where you can tune PID parameters in real-time and observe their effects on system behavior.

## What is a PID Controller?

A PID controller is a feedback control mechanism that calculates an error value (the difference between a desired setpoint and a measured value) and applies a correction based on three terms:

- **Proportional (Kp)**: Responds proportionally to the current error
- **Integral (Ki)**: Eliminates steady-state error by accumulating past errors
- **Derivative (Kd)**: Dampens oscillations by reacting to the rate of change

## Features

### Real-Time Visualization
- Live power vs. time chart showing both target (dashed line) and actual (solid line) power output
- 5-second rolling window displaying system behavior
- Visual feedback of control performance

### Interactive PID Tuning
- Adjust Kp, Ki, and Kd parameters on-the-fly using D-pad controls
- See immediate effects of parameter changes on system behavior
- Parameter selection indicated by underline

### System Dynamics Controls
- **Time Constant (TC)**: Simulates actuator lag/inertia (0-5 seconds)
- **Asymmetry**: Introduces constant disturbance forces (-2 to 2)

### Load Profile Recording & Playback
Record custom setpoint profiles using the crank, then replay them repeatedly while tuning PID parameters:

1. **Undock the crank** to enter recording mode
2. **Press A button** to start recording
3. **Adjust crank** to create your desired power profile (30 seconds)
4. **Dock the crank** to enter playback/tuning mode
5. **Tune PID parameters** while the profile loops

### Experiment Tracking
The simulator automatically tracks successful tuning experiments:
- Records up to 5 experiment results
- Each experiment captures Kp, Ki, Kd values and Mean Absolute Error (MAE)
- Highlights best-performing configuration
- Only records "clean" loops where parameters weren't changed mid-cycle

## Controls

| Input | Action |
|-------|--------|
| **Left/Right D-pad** | Select parameter (Kp, Ki, Kd, TC, Asym) |
| **Up/Down D-pad** | Adjust selected parameter |
| **A Button** | Pause/Resume (or start recording) |
| **B Button** | Toggle help overlay |
| **Crank** | Adjust target load (IDLE state) or record profile (RECORDING state) |
| **Dock/Undock Crank** | Switch between recording and playback modes |

## Application States

1. **IDLE**: Default state with constant 1000W setpoint
2. **READY**: Crank undocked, waiting to start recording
3. **RECORDING**: 30-second recording session capturing crank adjustments
4. **RECORDING_COMPLETE**: Recording finished, waiting for crank to dock
5. **PLAYBACK**: Looping through recorded profile, tuning PID parameters

## System Model

The simulator implements a **pure integrator plant** model commonly used in PID education:

- System position (power output) integrates velocity
- Control action (after time constant filter) becomes velocity command
- Asymmetry parameter adds constant velocity disturbance
- Position is clamped to 0-2000W range

This models systems like:
- Motor position control with velocity input
- Tank level control with flow rate input
- Temperature control with heating rate input

## Performance Metrics

- **Error**: Instantaneous difference between setpoint and actual power
- **MAE (Mean Absolute Error)**: 5-second rolling average of absolute error
  - Lower MAE indicates better control performance
  - Used to rank experiment results

## Development Setup

This is a Playdate Lua application. To build and run:

1. Install the [Playdate SDK](https://play.date/dev/)
2. Set `PLAYDATE_SDK_PATH` environment variable
3. Open folder in Visual Studio Code
4. Install recommended extensions (Lua, Playdate Debug)
5. Press `Ctrl+Shift+B` (or `Cmd+Shift+B` on Mac) to build
6. Simulator launches automatically

## Project Structure

```
PID/
├── source/
│   ├── main.lua           # Main application code (886 lines)
│   └── pdxinfo            # Playdate metadata
├── builds/
│   └── PIDController.pdx/ # Compiled Playdate executable
├── .vscode/               # VSCode configuration
│   ├── tasks.json         # Build task configuration
│   ├── launch.json        # Debug configuration
│   └── playdate-luacats/  # Lua type definitions for autocomplete
└── README.md
```

## Code Architecture

### Key Components

**Chart Rendering** (lines 221-300)
- Time series visualization with axes, grid lines, and labels
- Dual-line plotting (setpoint vs actual)
- Responsive coordinate mapping

**PID Controller** (lines 100-128)
- Classic PID implementation
- Anti-windup protection for integral term
- Error derivative calculation with smoothing

**System Dynamics** (lines 131-156)
- First-order lag filter for actuator response
- Integrator plant model
- Disturbance injection

**Recording State Machine** (lines 319-393)
- Five-state FSM managing record/playback workflow
- Automatic transitions based on crank dock/undock
- Profile buffering (600 points @ 0.05s intervals)

**Experiment Tracking** (lines 40-44, 785-816)
- Parameter snapshot at loop start
- Change detection during playback
- Result storage with MAE calculation

### Update Loop

The main `playdate.update()` function (lines 708-885) executes each frame:
1. Handle modal overlays (help, experiment results)
2. Update state machine
3. Process user inputs
4. Update physics/control at 20Hz (UPDATE_INTERVAL = 0.05s)
5. Render chart and UI

## Learning Objectives

This simulator helps users understand:
- How each PID term affects system response
- The impact of actuator lag on control performance
- Disturbance rejection through integral action
- The trade-off between responsiveness and stability
- Practical PID tuning through experimentation

## Technical Details

- **Language**: Lua
- **Framework**: Playdate SDK (CoreLibs/graphics, CoreLibs/timer)
- **Update Rate**: 20Hz physics updates, 30-50fps rendering
- **Display**: 400x240 monochrome LCD
- **Chart Resolution**: 330x150 pixels, 100 data points

## Author

Gareth Walker

## Version

1.0.0 (Build 1)

## License

Bundle ID: `com.garethwalker.pidcontroller`
