# Delta PLC Modbus Supervisor

A Raspberry Pi supervisor for a Delta DVP PLC running an existing automated filling line. The Pi acts as the operator console, the history layer and the remote access bridge. The ladder logic on the PLC stays the safety critical brain of the machine and nothing the Pi does can override it.

Read `CASE_STUDY.pdf` first for the engineering write up. The rest of this README tells you where each piece of the code lives.

## What it solves

The project sits in industrial automation, specifically a filling line on a factory floor. The plant owner had a working line driven by a Delta DVP PLC and wanted three things added on top of it. Live readings of every batch the line ran, remote start and stop from outside the panel, and a history layer so production data did not live only on the operator's clipboard. None of that could touch the ladder logic, because the line has to fail safe whether the Pi is on the network or not. We came in mid commissioning to fix a stalled supervisor build that had been timing out against the PLC for weeks. The fix was a Modbus address map correction. The result is a Pi that reads the line, drives the conveyor VFD and logs every batch, and a PLC that still owns the safe state.

## Folders

| Folder | What it is |
|---|---|
| `code/` | The C++ supervisor running on the Raspberry Pi. Talks Modbus RTU over RS485 to the Delta PLC and to the Delta VFD. Build is CMake based and links libmodbus. |
| `docs/` | Panel photos, address map reference, the commissioning meeting playbook the on site team used to verify each address against panel labels. |

## State

Deployed and running on the line. Ladder logic on the PLC is unchanged. The Pi is removable and the line keeps running without it.

## Build sketch

From the `code/` folder run `cmake -S . -B build` then `cmake --build build`. The binary expects an RS485 USB adapter on `/dev/ttyUSB0` by default. Override the serial port and PLC slave ID in the config block at the top of `main.cpp`.
