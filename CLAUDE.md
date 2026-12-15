# cubesat-adcs

Deterministic ADCS B-dot detumbling: portable C controller (core/), Python plant (sim/),
FreeRTOS firmware on STM32F407 in Renode (stm32/). Requirements: docs/requirements.md (ADCS-01..07).

## Commands (Windows, PowerShell)
- Full check: .\scripts\test.ps1
- Python tests: python -m unittest discover -s tests
- gcc commands must be a single line (line breaks caused a WinMain error before)

## Rules
- Never git push, never --force, never disable SSL verification. I commit and push myself.
- Do not commit Debug/, *.elf, *.exe, zips, or tool folders.
- core/ must stay portable C with no HAL includes; keep Python/C golden vectors in sync.
- Claims in README/CV must match what I have actually run: say "emulated STM32F407 in Renode", never "tested on hardware".
- I do CubeIDE builds and Renode runs by hand. Tell me exactly what to click or type, one step at a time.

## Current state
Step 8c done (verified in Renode): interrupt-driven UART, 100 ms vTaskDelayUntil control task, overrun/jitter counters. Next: timed closed loop with the plant, coil-off window (ADCS-02).

# Compact instructions
Keep: requirement IDs, current step, failing test names, file paths changed. Drop: tool output logs.