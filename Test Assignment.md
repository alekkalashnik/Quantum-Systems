
---

# Part 1: Test Plan
**Project:** VTOL Failsafe Logic Verification

**Module:** Flight Control Computer (FCC) - Battery Failsafe

**Test Strategy:** Black-box, Boundary Value Analysis, Fault Injection, Timing Verification, Deterministic Replay


### 1. Test Objective
To verify that the VTOL Flight Control System correctly transitions to the appropriate failsafe state (`RETURN_TO_HOME` vs. `EMERGENCY_LANDING`) based on critical battery telemetry combined with environmental constraints (Distance and Wind Speed).

Additionally validate:
- Deterministic behavior
- Robustness against sensor noise
- Reaction timing constraints
- Traceability via log analysis

### 2. Logic Truth Table (Derived from Requirements)
*Thresholds: Battery < 20%, Max Distance = 2 km, Max Wind = 35 km/h*

| ID | Battery | Distance | Wind Speed | **Expected Action** | Rationale |
|:---|:---|:---|:---|:---|:---|
| **TC01** | 19% | 1.0 km | 10 km/h | **RETURN_TO_HOME** | Crit Bat, Within Range, Low Wind |
| **TC02** | 19% | **2.1 km** | 10 km/h | **EMERGENCY_LANDING** | **Distance limit exceeded** |
| **TC03** | 19% | 1.0 km | **36 km/h** | **EMERGENCY_LANDING** | **Wind limit exceeded** |
| **TC04** | 19% | 2.1 km | 36 km/h | **EMERGENCY_LANDING** | Both limits exceeded (Robustness) |
| **TC05** | 21% | 5.0 km | 50 km/h | **CONTINUE_MISSION** | Battery not critical (Negative Test) |
| **TC06** | 19% | 2.0 km | 35 km/h | **RETURN_TO_HOME** | **Boundary Test** (Inclusive limits) |

### 3. Timing Validation
#### Requirement Extension
Mode transition must occur <= 500 ms from telemetry update. *(Derived from assumed FMEA hazard analysis.)*

#### Timing Test Case
| ID | Battery | Distance | Wind Speed | **Expected Action** | Timing |
|:---|:---|:---|:---|:---|:---|
| **TC07** | Battery 21% -> 19% | 2.5 km | > 35 km/h | **EMERGENCY_LANDING** | <= 500 ms |


#### Validation Method
- Capture injection timestamp.
- Capture mode transition timestamp.
- Validate delta <= 0.5 s.

### 4. Fault Injection Robustness

Failsafe logic must resist:
- Transient sensor spikes
- GPS jitter near threshold
- Telemetry oscillation
- Sensor dropout

#### Robustness Test Cases

| ID | Scenario | Expected |
|:---|:---|:---|
| **TC08** | Wind spike 36 km/h for 1 frame | No landing |
| **TC09** | GPS oscillates 1999 m <-> 2001 m | Stable deterministic action |
| **TC10** | Battery oscillates 20% <-> 19% | No mode thrashing |
| **TC11** | Wind sensor dropout | Safe fallback |

These validate:
- Hysteresis
- Debounce filtering
- State stability

### 5. Deterministic Reproducibility

To ensure CI stability, controls implemented:
- Fixed simulator random seed
- Scripted wind profile
- Fixed GPS initial coordinates
- Fixed altitude
- Deterministic telemetry injection timing

Example simulator launch:

```bash
gazebo world.world --seed 12345
```

This ensures identical behavior across runs.

### 6. Log Strategy

Safety validation requires full traceability.

Logs captured:
- FCC internal logs
- Mode transitions
- Failsafe trigger reason
- Telemetry history
- MAVLink raw stream dump
- Simulator logs

Timing metrics:
- Injection timestamp
- Mode switch timestamp

Log validation:
- Correct mode
- Correct reason code
- Correct timing
- No oscillations

If logs disagree with expected result, the pipeline fails.

### 7. Entry & Exit Criteria
- **Entry:** Firmware version tagged, HIL calibrated, Simulator deterministic seed applied, Logging enabled
- **Exit:** All critical safety cases pass, No timing violations, No mode oscillation, Logs archived, CI pipeline green


---

# Part 2: Automated Test Script
I have chosen **Robot Framework** for this task. It is the industry standard for HIL/Embedded testing due to its keyword-driven approach and easy integration with Python (for MAVLink/Serial communication).

**File:** `vtol_failsafe_test.robot`

```robotframework
*** Settings ***
Documentation     VTOL Battery Failsafe Scenario Testing.
...               Validates logic for Return vs Land Now based on distance and wind.
Library           ./FlightControllerLibrary.py    # Custom Python wrapper for MAVLink/Serial
Suite Setup       Connect To Flight Controller
Suite Teardown    Disconnect Flight Controller

*** Variables ***
${CRITICAL_BATTERY}    19
${SAFE_BATTERY}        25
${NEAR_DISTANCE}       1500    # Meters
${FAR_DISTANCE}        2500    # Meters
${CALM_WIND}           10      # km/h
${STORM_WIND}          40      # km/h
${TIMING_LIMIT}        0.5     # seconds

*** Test Cases ***
Scenario: Emergency Landing Due To Excessive Distance
    [Documentation]    Requirement: If Bat < 20% AND Distance > 2km -> Execute Emergency Landing.
    [Tags]             critical    safety    hil
    
    # 1. Preconditions: VTOL is flying normally
    Given VTOL Is Armed And Flying
    
    # 2. Inject Scenario Data (High Distance, Low Battery)
    When Telemetry Reports Wind Speed Of    ${CALM_WIND}
    And Telemetry Reports Distance Home     ${FAR_DISTANCE}
    And Telemetry Reports Battery Level     ${CRITICAL_BATTERY}
    Wait Until Keyword Succeeds    2s    100ms
    
    # 3. Validation
    Then Flight Mode Should Change To       EMERGENCY_LANDING
    And Alert Message Should Be             CRITICAL_BATTERY_LANDING_IMMEDIATE


Scenario: Timing Validation For Emergency Landing

    Given VTOL Is Armed And Flying
    And Telemetry Reports Distance Home     ${FAR_DISTANCE}
    And Telemetry Reports Wind Speed Of     ${CALM_WIND}
    ${start}=    Get Timestamp
    And Telemetry Reports Battery Level    ${CRITICAL_BATTERY}
    Wait Until Keyword Succeeds    2s    100ms
...    Flight Mode Should Change To    EMERGENCY_LANDING
    ${end}=      Get Timestamp
    ${delta}=    Evaluate    ${end} - ${start}
    Should Be True    ${delta} <= ${TIMING_LIMIT}

Ignore Transient Wind Spike
    Given VTOL Is Armed And Flying
    And Telemetry Reports Distance Home     ${NEAR_DISTANCE}
    And Telemetry Reports Battery Level     ${CRITICAL_BATTERY}
    Telemetry Reports Wind Speed Of         36
    Sleep    100ms
    Telemetry Reports Wind Speed Of         ${CALM_WIND}
    Sleep    1s
    Flight Mode Should Change To            RETURN_TO_HOME


*** Keywords ***
VTOL Is Armed And Flying
    Set Flight Mode    LOITER
    Arm Drone
    Takeoff    altitude=50
    Sleep    2s

Telemetry Reports Battery Level
    [Arguments]    ${percentage}
    # In a real HIL, this sends a MAVLink message injecting battery voltage
    Inject Battery Data    percentage=${percentage}

Telemetry Reports Distance Home
    [Arguments]    ${meters}
    # Simulates GPS coordinates relative to home
    Inject GPS Position    distance_from_home=${meters}

Telemetry Reports Wind Speed Of
    [Arguments]    ${kph}
    # Injects pitot tube or wind estimation data
    Inject Wind Data    speed=${kph}

Flight Mode Should Change To
    [Arguments]    ${expected_mode}
    # Polls the flight controller for current mode
    ${current_mode}=    Get Current Flight Mode
    Should Be Equal    ${current_mode}    ${expected_mode}
    ...    msg=Failsafe logic failed! Expected ${expected_mode} but got ${current_mode}

Get Timestamp
    [Documentation]    Returns a monotonic high-resolution timestamp for elapsed-time checks.
    ${ts}=    Evaluate    time.perf_counter()    modules=time
    [Return]    ${ts}
```

---

# Part 3: Test Setup (HIL/SIL Architecture)

To execute the script above, we need an environment that tricks the Flight Control Computer (FCC) into believing it is flying.

### Sketch Description

1.  **Test Host (PC):**
    *   Runs **Jenkins** (CI) and **Robot Framework**.
    *   Runs the **Physics Simulator** (e.g., Gazebo, X-Plane, or AirSim). This calculates the physics: "If motors spin at X speed + Wind is Y, drone moves to Z."

2.  **Interface (The "Bridge"):**
    *   **MavProxy / Serial Bridge:** Connects the USB/UART port of the physical flight controller to the simulator on the PC.

3.  **Device Under Test (Hardware-in-the-Loop):**
    *   **The FCC (e.g., Pixhawk / Cube):** This is the real hardware running the real C++ firmware.
    *   It receives sensor data (injected via USB) believing it comes from real sensors.
    *   It outputs Motor PWM signals (captured by the simulator).

### Diagram Representation

```text
+---------------------------------------------------------------+
|                        TEST HOST PC                           |
|                                                               |
|  [ Robot Framework ] <---> [ Python Test Lib ]                |
|           |                          ^                        |
|           v                          | (Telemetry validation) |
|  [ Physics Sim (Gazebo) ] <--> [ MAVLink Bridge ]             |
|    (Generates GPS,             (Serial/UDP)                   |
|     Wind, Battery data)              ^                        |
+--------------------------------------|------------------------+
                                       | USB / UART
                                       v
                           +------------------------+
                           |  FLIGHT CONTROLLER     |
                           |  (Device Under Test)   |
                           |  - Mode State Machine  |
                           |  - Failsafe Logic      |
                           |  - Internal Flight Log |
                           +------------------------+
```

---

# Bonus: Continuous Integration Configuration

Here is a GitHub Actions workflow configuration. This pipeline ensures that every time a developer commits a change to the flight code, we run the HIL/SIL simulation test.

**File:** `.github/workflows/vtol_hil_test.yaml`
