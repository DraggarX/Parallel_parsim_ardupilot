# Parallel ArduPilot Simulation Runner

## Description
Python script for running parallel ArduPilot simulations using MATLAB Simulink parsim functionality. The script launches multiple ArduPilot instances through WSL and coordinates them with MATLAB Engine for parallel simulation execution.

## Features
- **Parallel Simulation**: Runs multiple ArduPilot instances simultaneously
- **MATLAB Integration**: Uses MATLAB Engine for Simulink model execution
- **WSL Support**: Launches ArduPilot through Windows Subsystem for Linux
- **UDP Communication**: Establishes UDP connections between MATLAB and ArduPilot instances
- **Automatic Setup**: Creates separate directories for each ArduPilot instance

## Requirements
- Python 3.x
- MATLAB with Simulink
- MATLAB Engine for Python
- WSL (Windows Subsystem for Linux)
- ArduPilot SITL environment in WSL

## Configuration
- `NUM_EXPERIMENTS`: Number of parallel simulations (default: 2)
- `BASE_PORT`: Starting UDP port (default: 14552)
- `MODEL`: Simulink model name (default: 'KRECHET__47_upd')
- `MODEL_DIR`: Path to model directory

## Usage
```bash
python version_2.3.py
```

## Workflow
1. Launches MATLAB Engine
2. Starts multiple ArduPilot instances in WSL
3. Configures SimulationInput objects for each instance
4. Executes parallel simulations using parsim
5. Reports simulation status and results

## Output
- Console messages for each simulation step
- Status reports for each experiment
- Error messages if simulations fail

## Notes
- Each ArduPilot instance runs in a separate directory to avoid conflicts
- UDP ports are automatically assigned starting from BASE_PORT
- The script includes diagnostic functions for troubleshooting
