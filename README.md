# 2-Wheel PID Line Follower Robot

Complete hardware schematic, BOM, 2D chassis CAD, and Arduino PID firmware for a 2-wheel differential-drive line follower.

## Repository Structure
- `hardware/line_follower.kicad_pro` & `hardware/line_follower.kicad_sch` — Direct-wired KiCad schematic (Arduino Nano + TB6612FNG + SmartElex 5-IR Analog + 5V Buck + 470 uF cap + 4A fuse)
- `hardware/BOM.md` — Component list (Robu.in), pin-to-pin map, and stall-current check
- `cad/chassis_layout_detailed.png` — Dimensioned 2D top & side CAD (`150 mm` wheelbase, `100 mm` look-ahead, `4 mm` sensor height, rear caster, custom motor mount risers)
- `firmware/line_follower_pid.ino` — C++ firmware with 4s `rMin/rMax` calibration, fixed `10 ms` `micros()` loop, anti-windup, and `400 ms` line-lost safety timeout

## Chassis Layout
![2D Chassis CAD](cad/chassis_layout_detailed.png)
