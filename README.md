# VTOL Failsafe Test Assignment

This repository contains a QA test assignment for validating VTOL emergency failsafe behavior under critical battery conditions using Robot Framework, Gazebo physics simulation, and a MAVLink bridge.

## Objective
Validate the flight control failsafe logic for this rule set:
- Critical battery: `< 20%`
- Return-to-home allowed when: `distance <= 2 km` and `wind <= 35 km/h`
- Emergency landing required when: `distance > 2 km` or `wind > 35 km/h`

## Repository Structure
- `Test Assignment.md`: Main deliverable with:
  - Part 1: test plan (logic matrix, timing, robustness, reproducibility, logging)
  - Part 2: Robot Framework test script example and keywords
  - Part 3: HIL/SIL setup sketch
- `.github/workflows/vtol_hil_test.yaml`: GitHub Actions CI workflow for HIL/SIL execution on a self-hosted runner.