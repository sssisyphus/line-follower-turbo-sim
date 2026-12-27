# Line Follower Turbo — PID Verification

Control-loop sandbox in Python/Pygame for implementing, tuning, and visually
confirming PID line-following logic prior to STM32 deployment.

## Quick Start
pip install pygame
python main.py

## Test Options 
| Key | Test |
|---|---|
| `0` | Test basic movement and move line follower to starting position |
| `1` | PID tuning verification |
| `2` | stm32\PCB verification from setup, starting, ending |

## Controls
| Key | Action |
|---|---|
| `w`,`a`,`s`,'d' | up / left / down / right |
