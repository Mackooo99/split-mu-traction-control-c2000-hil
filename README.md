# Split-μ Traction and Yaw Control: TI C2000 Controller with Typhoon HIL

Traction and yaw control for a front-wheel-drive electric vehicle with one motor per front wheel, driving on a **split-μ road** (different friction under the left and right wheel). The vehicle, motors and road are simulated in real time on a **Typhoon HIL404**, and the controller runs on a **TI TMS320F28379D** (C2000) microcontroller connected to the HIL through analog I/O (**controller-in-the-loop**).

| Part | Author |
| --- | --- |
| Typhoon HIL vehicle dynamics model, induction-machine control code and the model documentation below (everything outside `controller/`) | [Ognjen Peric](https://github.com/ognjen217) |
| Embedded controller, HIL I/O interface and unit tests (`controller/`) | [Marija Ninković](https://github.com/Mackooo99) |

## Embedded controller (`controller/traction_controll_f28379d_v1/traction_control_f28379d`)

The controller runs in a 10 kHz ADC-triggered interrupt (`lab_main.c`): read sensors → `Controller_step()` → write safe current references.

```text
HIL AO ──ADC──> hardware_io.c ──> signal_scaling.c ──> ControllerInputs
                                                        │
                 ┌──────────────────────────────────────┤
                 ▼                       ▼              ▼
     traction_controller.c       yaw_controller.c   fault checks
      (per-wheel slip PI)      (yaw rate/angle + Fx feedforward)
                 └───────────┬───────────┘
                             ▼
                    safety_allocator.c  ──> iq_safe_FL / iq_safe_FR
                             │
                  ePWM7 ──> PWM-DAC3/4 ──> HIL AI5/AI6
```

- **Traction controller** (`app/traction_controller.c`): per-wheel slip filtering, PI control towards the reference slip with anti-windup, integrator decay and saturation, hysteresis with confirmation counters for activation and release, and separate apply/release rate limits on the current reduction.
- **Yaw controller** (`app/yaw_controller.c`): tracks yaw-rate and yaw-angle references, with a feedforward term from the left/right longitudinal force difference, dead zones, command limit and slew-rate limit.
- **Safety allocator** (`app/safety_allocator.c`): combines the driver request with the traction reductions and the yaw command into safe q-axis current references per wheel, with NaN-safe clamping; on an input or hardware fault the controller falls back to a safe current.
- **Hardware I/O** (`hardware/`): ADC channel mapping, scaling to physical units, sign restoration of driver currents, input-range fault detection, and output through ePWM7 and the PWM-DAC to the HIL analog inputs.
- All tuning parameters are in `app/controller_config.h`.

### Unit tests

The control logic is plain C99 and is tested on a PC, without the microcontroller:

```bash
cd controller/traction_controll_f28379d_v1/traction_control_f28379d
gcc -std=c99 -Wall -I. -Iapp tests/test_controller.c app/controller.c \
    app/traction_controller.c app/yaw_controller.c app/safety_allocator.c -lm -o test_controller
./test_controller
gcc -std=c99 -Wall -I. -Iapp tests/test_signal_scaling.c hardware/signal_scaling.c -lm -o test_signal_scaling
./test_signal_scaling
```

The same tests run in GitHub Actions on every push (`.github/workflows/controller-tests.yml`).

### Building for the F28379D

Open the folder as a project in Code Composer Studio (C2000 compiler). TI C2000Ware `driverlib` and device-support files are included under `device/` (vendor code). `experiments/` holds the stand-alone HIL I/O validation program and is excluded from the build.

### Status

- Controller → HIL output path (ePWM7 → PWM-DAC → AI5/AI6) and HIL → controller analog inputs have been validated on the bench.
- Closed-loop split-μ experiments use a straight-line scenario with zero yaw references.
- Downloading the program over the XDS100 debug probe was still unresolved in the latest bench session; see `HIL_TCS_handoff_status_2026-07-21.txt` (in Serbian) for the detailed bench status and channel mapping.

---

# SMSM BigP 2-Inverter Vehicle Dynamics Model

Typhoon HIL schematic model for a simplified front-wheel-drive electric vehicle with two independently controlled PMSM/SMSM traction motors, one motor per driven front wheel.

Latest documented schematic:

```text
SMSM_bigP_2inv_controlled.tse
```

The model extends the original two-motor speed-control schematic by adding:

- tire/road interaction through `road_surface_model`
- longitudinal wheel slip calculation
- road-friction scaling through `muFL` and `muFR`
- longitudinal vehicle-speed integration
- simplified yaw dynamics
- slip/traction control
- yaw/split-μ control
- safety allocator that overrides driver/speed-loop torque demand through safe `iq` references

---

## 1. High-level overview

The model represents a simplified electric vehicle with:

```text
front-left wheel  <- PMSM/SMSM motor FL <- inverter FL <- FOC FL
front-right wheel <- PMSM/SMSM motor FR <- inverter FR <- FOC FR
```

The vehicle is front-wheel drive. Each front wheel is driven by its own synchronous motor and inverter. The left and right motors are controlled independently, which allows torque reduction per wheel when slip or yaw instability is detected.

The model focuses on:

1. PMSM motor electrical and mechanical dynamics.
2. Field-oriented control of both motors.
3. Wheel speed and longitudinal slip.
4. μ-slip tire-road interaction.
5. Longitudinal vehicle speed.
6. Simplified yaw dynamics caused by unequal left/right longitudinal forces.
7. Traction control through slip reduction.
8. Yaw/split-μ control through left/right torque reduction.
9. Safety override over the driver's/speed controller's demanded `iq`.

The main purpose of the model is to test whether the vehicle can remain stable when one or both driven wheels encounter a low-friction surface such as ice, water, or other low-μ road conditions.

---

## 2. Main architecture

```mermaid
flowchart TD
    Driver["SCADA speed reference<br/>nr / nr1"] --> SpeedPI["Speed PI controllers"]
    SpeedPI --> iqDriver["iq_driver_FL / iq_driver_FR"]

    iqDriver --> Alloc["safety allocator"]

    MotorFL["PMSM FL"] --> Road["road_surface_model"]
    MotorFR["PMSM FR"] --> Road

    Road --> TloadFL["Tload_FL / fl load"]
    Road --> TloadFR["Tload_FR / fr load"]

    TloadFL --> MotorFL
    TloadFR --> MotorFR

    Road --> SlipFL["slip_FL"]
    Road --> SlipFR["slip_FR"]
    Road --> FxFL["Fx_FL"]
    Road --> FxFR["Fx_FR"]
    Road --> Vveh["v_vehicle"]
    Road --> MuFL["muFL"]
    Road --> MuFR["muFR"]

    FxFL --> YawModel["yaw_model"]
    FxFR --> YawModel

    YawModel --> YawRate["yaw_rate"]
    YawModel --> YawAngle["yaw_angle"]

    SlipFL --> SlipCtrl["slip_controller"]
    SlipFR --> SlipCtrl

    FxFL --> YawCtrl["yaw_controller"]
    FxFR --> YawCtrl
    YawRate --> YawCtrl
    YawAngle --> YawCtrl

    SlipCtrl --> dSlip["delta_iq_slip_FL / FR"]
    YawCtrl --> dYaw["delta_iq_yaw_FL / FR"]

    dSlip --> Alloc
    dYaw --> Alloc

    Alloc --> iqSafeFL["iq_ref_FL_safe"]
    Alloc --> iqSafeFR["iq_ref_FR_safe"]

    iqSafeFL --> FOCFL["FOC FL"]
    iqSafeFR --> FOCFR["FOC FR"]

    FOCFL --> SVMFL["SVM FL"]
    FOCFR --> SVMFR["SVM FR"]

    SVMFL --> InvFL["Three Phase Inverter FL"]
    SVMFR --> InvFR["Three Phase Inverter FR"]

    InvFL --> MotorFL
    InvFR --> MotorFR
```

---

## 3. Main schematic subsystems

### 3.1 PMSM motors

Components:

```text
FR
FL
```

Both are `Three Phase Permanent Magnet Synchronous Machine` components.

Important motor parameters are initialized in `model_init`:

```python
Udc = 600
n = 2809
Rs0 = 24.88e-3
Ld = 0.59e-3
Lq = 1.75e-3
P = 4
Fpm = 0.243
J = 1
```

The model enables:

```text
electromagnetic torque output
mechanical speed output
mechanical angle output
model load torque input
```

The mechanical load torque is not fixed. It is supplied by `road_surface_model` through:

```text
road_surface_model.fl load -> FL.load_in
road_surface_model.fr load -> FR.load_in
```

---

### 3.2 Three-phase inverters

Components:

```text
Trofazni invertor
Trofazni invertor1
```

The inverters use internal modulation:

```text
ctrl_src = Internal modulator
```

The FOC/SVM logic generates the modulating signals:

```text
InA
InB
InC
```

The enable signal is shared through the SCADA input `EI` and is observed through:

```text
En_FR
En_FL
```

---

### 3.3 Motor control subsystems

The model contains two motor-control branches:

```text
Subsystem5 -> FR motor control
Subsystem4 -> FL motor control
```

Each branch implements:

1. speed reference input
2. measured speed feedback
3. speed PI regulator
4. `iq` reference generation
5. `d/q` current control
6. decoupling/feedforward terms
7. inverse transformation
8. SVM modulation

The speed references are:

```text
FR speed reference: nr
FL speed reference: nr1
```

The speed controller outputs are:

```text
FR driver torque/current demand: iqr / iq_driver_FR
FL driver torque/current demand: iqr1 / iq_driver_FL
```

After the safety allocator, the q-axis references become:

```text
FR safe q-current reference: iq_ref_FR_safe
FL safe q-current reference: iq_ref_FL_safe
```

---

### 3.4 road_surface_model

This subsystem connects motor dynamics to vehicle/wheel-road dynamics.

Inputs:

```text
omega_FL
omega_FR
```

Outputs:

```text
fl load
fr load
slip_FL
slip_FR
v_vehicle
muFL
muFR
Fx_FL
Fx_FR
```

Main calculations:

#### Wheel peripheral speed

```text
v_wheel_FL = omega_FL * Gain_v_wheel
v_wheel_FR = omega_FR * Gain_v_wheel
```

where:

```python
Gain_v_wheel = Rw / ig
Rw = 0.30
ig = 10.0
```

#### Slip ratio

For each wheel:

```text
slip = (v_wheel - v_vehicle) / max(abs(v_vehicle), abs(v_wheel), 0.10)
```

Then slip is saturated to:

```text
-1 <= slip <= 1
```

#### μ-slip curve

The lookup table is:

```text
slip: [0, 0.02, 0.05, 0.10, 0.15, 0.20, 0.30, 0.50, 1.00]
mu:   [0, 0.25, 0.55, 0.90, 1.00, 0.95, 0.80, 0.60, 0.40]
```

This means the longitudinal friction coefficient reaches its maximum around:

```text
slip ≈ 0.15
```

The SCADA friction scalars are:

```text
mu_scalefl -> muFL
mu_scalefr -> muFR
```

#### Longitudinal tire force

For each front wheel:

```text
Fx = mu(slip) * mu_scale * Fz * sign(slip)
```

#### Load torque returned to motor

```text
Tload = Fx * Gain_Rw_Tload
```

where:

```python
Gain_Rw_Tload = Rw / (ig * eta_g)
eta_g = 0.95
```

#### Longitudinal vehicle speed

The road model sums front-wheel longitudinal forces:

```text
F_total = Fx_FL + Fx_FR
```

and integrates:

```text
a_vehicle = F_total / m
v_vehicle = integral(a_vehicle)
```

Vehicle mass:

```python
m = 1200.0
```

---

### 3.5 yaw_model

The yaw model is a minimal longitudinal-yaw model. It does not include lateral tire dynamics, steering, side-slip angle, or rear-wheel dynamics.

Inputs:

```text
Fx_FL
Fx_FR
```

Main equation:

```text
Mz = tf/2 * (Fx_FR - Fx_FL)
```

Yaw dynamics:

```text
yaw_rate_dot = (Mz - cyaw * yaw_rate) / Iz
yaw_angle_dot = yaw_rate
```

Parameters:

```python
tf = 1.55
Iz = 1800.0
cyaw = 300.0
```

Outputs:

```text
yaw_rate
yaw_angle
```

Interpretation:

- If `Fx_FR > Fx_FL`, then `Mz > 0`.
- If `Fx_FL > Fx_FR`, then `Mz < 0`.
- If `Fx_FL ≈ Fx_FR`, then yaw moment is approximately zero.

---

### 3.6 slip_controller

The slip controller detects excessive wheel slip and requests q-current reduction.

Inputs:

```text
slip_FL
slip_FR
```

Outputs:

```text
delta_iq_slip_FL
delta_iq_slip_FR
tc_active
```

Current implemented logic uses hysteresis.

Controller parameters:

```c
lambda_ref = 0.12
lambda_on  = 0.14
lambda_off = 0.125
Kslip_iq   = 120.0
```

Behavior:

```text
TC turns ON  when slip > 0.14
TC turns OFF when slip < 0.125
```

When active:

```text
delta_iq_slip = Kslip_iq * max(0, slip - lambda_ref)
```

The hysteresis was added to prevent chattering around the slip threshold.

---

### 3.7 yaw_controller

The yaw controller requests torque reduction on the side that produces excessive yaw moment.

Inputs:

```text
Fx_FL
Fx_FR
yaw_rate
yaw_angle
```

Outputs:

```text
delta_iq_yaw_FL
delta_iq_yaw_FR
yaw_active
```

Main logic:

```c
yaw_metric = Kyaw_r * yaw_rate + Kyaw_psi * yaw_angle
```

Parameters:

```c
Kyaw_r = 80.0
Kyaw_psi = 30.0
Kforce_iq = 0.002
yaw_dead = 0.02
force_dead = 100.0
```

If yaw is positive:

```text
reduce FR torque
```

If yaw is negative:

```text
reduce FL torque
```

Additionally, the controller uses force imbalance:

```text
Fx_diff = Fx_FR - Fx_FL
```

If `Fx_FR > Fx_FL`, it requests reduction on FR.

If `Fx_FL > Fx_FR`, it requests reduction on FL.

---

### 3.8 safety allocator

The safety allocator combines driver/speed-loop demand with slip and yaw reductions.

Inputs:

```text
iq_driver_FL
iq_driver_FR
delta_iq_slip_FL
delta_iq_slip_FR
delta_iq_yaw_FL
delta_iq_yaw_FR
tc_active
yaw_active
```

Outputs:

```text
iq_ref_FL_safe
iq_ref_FR_safe
safety_active
```

The allocator implements reduction-only behavior:

```text
iq_ref_FL_safe = iq_driver_FL - delta_iq_slip_FL - delta_iq_yaw_FL
iq_ref_FR_safe = iq_driver_FR - delta_iq_slip_FR - delta_iq_yaw_FR
```

with saturation:

```text
0 <= iq_ref_safe <= iq_driver
```

This means the safety system can reduce positive motor torque, but it cannot command additional acceleration beyond the speed controller demand.

Current limitation:

```text
Negative q-current / regenerative braking is not supported by this allocator version.
```

If `iq_driver` becomes negative, the safe reference is clipped to zero.

---

## 4. What is modeled

### Modeled

| Area | Included |
|---|---|
| PMSM motor electrical dynamics | yes |
| PMSM mechanical dynamics | yes |
| Three-phase inverter | yes |
| FOC / vector control | yes |
| Speed PI control | yes |
| d-axis and q-axis current PI control | yes |
| SVM modulation | yes |
| Wheel peripheral speed | yes |
| Gear ratio between motor and wheel | yes |
| Longitudinal slip ratio | yes |
| μ-slip tire-road curve | yes |
| Different left/right road friction | yes |
| Longitudinal tire force | yes |
| Load torque feedback to motors | yes |
| Longitudinal vehicle speed | yes |
| Simplified yaw moment from left/right force difference | yes |
| Yaw rate and yaw angle | yes |
| Slip/traction control | yes |
| Yaw/split-μ torque reduction | yes |
| Safety allocator | yes |
| SCADA road-friction inputs | yes |
| SCADA inverter enable | yes |

---

## 5. How control works

The model has a hierarchical control structure.

### 5.1 Normal operating mode

When no slip or yaw instability is detected:

```text
iq_ref_FL_safe = iq_driver_FL
iq_ref_FR_safe = iq_driver_FR
```

The safety allocator behaves like a pass-through.

The speed regulators determine the required q-axis current. The current controllers then drive the motors through FOC and SVM.

---

### 5.2 Slip-control mode

When one wheel exceeds the slip threshold:

```text
slip > 0.14
```

the slip controller activates and calculates:

```text
delta_iq_slip = 120 * max(0, slip - 0.12)
```

This reduction is sent to the allocator.

Example:

```text
if slip_FL is too high:
    delta_iq_slip_FL > 0
    iq_ref_FL_safe decreases
    iq_meas_FL decreases
    Te_FL decreases
    slip_FL should reduce or settle near the useful slip region
```

---

### 5.3 Yaw/split-μ mode

When left and right tire forces are different:

```text
Fx_FR != Fx_FL
```

the vehicle receives a yaw moment:

```text
Mz = tf/2 * (Fx_FR - Fx_FL)
```

The yaw controller reduces the motor torque on the side causing excessive yaw.

Example for split-μ:

```text
muFL low, muFR high
```

Expected behavior:

```text
FL wheel may slip -> reduce FL through slip_controller
FR produces larger force -> reduce FR through yaw_controller
```

This protects straight-line stability by reducing the left/right force imbalance.

---

### 5.4 Safety override

The safety allocator gives priority to slip/yaw safety over the driver's/speed-loop demand.

Conceptually:

```text
driver/speed loop asks for torque
safety layer checks slip and yaw
safety layer may reduce torque
FOC tracks the reduced safe current reference
```

This matches the intended safety behavior:

```text
The driver can request acceleration,
but traction/yaw control may reduce motor torque to prevent instability.
```

---

## 6. Probe signal documentation

This section documents the Probe signals currently present in the latest `.tse` file.

### 6.1 Top-level / vehicle-level probes

| Probe | Meaning |
|---|---|
| `v_vehicle` | Longitudinal vehicle speed from `road_surface_model`. |
| `muFL` | Effective road-friction coefficient/scaling on front-left wheel after μ-slip lookup and SCADA scaling. |
| `muFR` | Effective road-friction coefficient/scaling on front-right wheel after μ-slip lookup and SCADA scaling. |
| `Fx_FL` | Longitudinal tire force generated by front-left wheel. |
| `Fx_FR` | Longitudinal tire force generated by front-right wheel. |
| `yaw_rate` | Vehicle yaw rate from `yaw_model`. |
| `yaw_angle` | Integrated yaw angle from `yaw_model`. |
| `iq_driver_FL` | q-axis current demand from FL speed regulator before safety reduction. |
| `iq_driver_FR` | q-axis current demand from FR speed regulator before safety reduction. |
| `iq_ref_FL_safe` | Final safe q-axis current reference for FL after safety allocation. |
| `iq_ref_FR_safe` | Final safe q-axis current reference for FR after safety allocation. |
| `delta_iq_slip_FL` | q-current reduction request associated with FL slip control. |
| `delta_iq_slip_FR` | q-current reduction request associated with FR slip control. |
| `tc_active` | Traction/slip controller active flag. |
| `yaw_active` | Yaw/split-μ controller active flag. |
| `safety_active` | Safety allocator active flag; true if TC or yaw branch is active. |
| `Tload_FL` | Load torque returned from road model to FL motor. |
| `Tload_FR` | Load torque returned from road model to FR motor. |
| `Te_FL` | Electromagnetic torque of FL motor. |
| `Te_FR` | Electromagnetic torque of FR motor. |
| `En_FL` | Enable signal applied to FL inverter. |
| `En_FR` | Enable signal applied to FR inverter. |

Recommended additional derived metric:

```text
Iq_cut_FL = iq_driver_FL - iq_ref_FL_safe
Iq_cut_FR = iq_driver_FR - iq_ref_FR_safe
```

This is often the most reliable way to quantify actual safety intervention.

---

### 6.2 Root-level motor probes

| Probe | Meaning |
|---|---|
| `theta` | Electrical rotor angle for FR branch, obtained from mechanical angle multiplied by pole pairs. |
| `theta1` | Electrical rotor angle for FL branch, obtained from mechanical angle multiplied by pole pairs. |
| `P` | Mechanical power proxy for FR branch, computed from torque and speed. |
| `P1` | Mechanical power proxy for FL branch, computed from torque and speed. |

---

### 6.3 FL controller probes

These are inside `Subsystem4`, the FL motor-control branch.

| Probe | Meaning |
|---|---|
| `Nr` | FL speed reference from SCADA input `nr1`. |
| `n` | FL normalized measured speed feedback. |
| `Iqr` | FL q-axis current reference before/inside current-loop path. |
| `iqr1` | FL q-axis current reference/tag signal. |
| `Iq` | FL measured q-axis current. |
| `iq_meas_FL` | FL measured q-axis current, clearer duplicate probe. |
| `Id1` | FL measured d-axis current. |
| `id_meas_FL` | FL measured d-axis current, clearer duplicate probe. |
| `Idr` | FL d-axis current reference. |
| `Uqm1` | FL q-axis voltage/control output before modulation. |
| `Udm1` | FL d-axis voltage/control output before modulation. |
| `PIq` | FL q-axis PI/control diagnostic signal. |
| `PIq1` | FL q-axis PI/control diagnostic signal after/inside modulation path. |
| `Uma1` | FL phase/modulation signal A. |
| `Umb1` | FL phase/modulation signal B. |
| `Umc1` | FL phase/modulation signal C. |

---

### 6.4 FR controller probes

These are inside `Subsystem5`, the FR motor-control branch.

| Probe | Meaning |
|---|---|
| `Nr1` | FR speed reference from SCADA input `nr`. |
| `n1` | FR normalized measured speed feedback. |
| `Iqr1` | FR q-axis current reference before/inside current-loop path. |
| `iqr` | FR q-axis current reference/tag signal. |
| `Iq1` | FR measured q-axis current. |
| `iq_meas_FR` | FR measured q-axis current, clearer duplicate probe. |
| `Id` | FR measured d-axis current. |
| `id_meas_FR` | FR measured d-axis current, clearer duplicate probe. |
| `Idr1` | FR d-axis current reference. |
| `Uqm` | FR q-axis voltage/control output before modulation. |
| `Udm` | FR d-axis voltage/control output before modulation. |
| `PIq2` | FR q-axis PI/control diagnostic signal. |
| `PIq3` | FR q-axis PI/control diagnostic signal after/inside modulation path. |
| `Uma` | FR phase/modulation signal A. |
| `Umb` | FR phase/modulation signal B. |
| `Umc` | FR phase/modulation signal C. |

---

### 6.5 road_surface_model probes

These are inside `road_surface_model`.

| Probe | Meaning |
|---|---|
| `v_wheel_fl` | Front-left wheel peripheral speed calculated from motor speed and gear ratio. |
| `v_wheel_FR` | Front-right wheel peripheral speed calculated from motor speed and gear ratio. |
| `slip_fl` | Front-left longitudinal slip ratio. |
| `slip_fr` | Front-right longitudinal slip ratio. |
| `mu_FL` | FL effective tire-road friction value used for force calculation. |
| `mu_FR` | FR effective tire-road friction value used for force calculation. |
| `fl_load` | Load torque sent from road model to FL motor. |
| `fr_load` | Load torque sent from road model to FR motor. |
| `v_vehicle_` | Internal longitudinal vehicle-speed signal. |
| `muscale_test_fl` | Diagnostic probe for the FL SCADA μ scaling input. |

---

## 7. Typical test scenarios

### 7.1 Symmetric low-μ traction test

Purpose: test slip regulation without yaw.

```text
0.00–0.40 s:
    muFL = high
    muFR = high

0.40–0.80 s:
    muFL = low
    muFR = low
```

Expected:

```text
slip_FL ≈ slip_FR
Fx_FL ≈ Fx_FR
yaw_rate ≈ 0
tc_active = 1 during low-μ interval
iq_ref_FL_safe and iq_ref_FR_safe decrease together
```

---

### 7.2 Split-μ yaw test

Purpose: test yaw/split-μ regulation.

```text
0.00–0.40 s:
    muFL = high
    muFR = high

0.40–1.20 s:
    muFL = low
    muFR = high
```

Expected:

```text
slip_FL increases
Fx_FR > Fx_FL
yaw_rate starts changing
delta_iq_slip_FL activates
delta_iq_yaw_FR activates
iq_ref_FL_safe decreases
iq_ref_FR_safe also decreases to reduce yaw moment
```

Mirrored version:

```text
muFL = high
muFR = low
```

Expected mirrored response:

```text
slip_FR increases
delta_iq_slip_FR activates
delta_iq_yaw_FL activates
yaw direction reverses
```

---

## 8. Performance metrics

Useful metrics for evaluating regulation:

### Slip metrics

```text
slip_peak_FL
slip_peak_FR
slip_RMSE_to_target
slip_settling_time
time_inside_0.15_plus_minus_0.02_band
```

### Yaw metrics

```text
yaw_rate_peak
yaw_angle_peak
yaw_rate_settling_time
final_yaw_angle
```

### Force-balance metrics

```text
Delta_Fx = Fx_FR - Fx_FL
Delta_Fx_RMS
Delta_Fx_peak
Mz = tf/2 * Delta_Fx
```

### Current-control metrics

```text
iq_tracking_error_FL = iq_ref_FL_safe - iq_meas_FL
iq_tracking_error_FR = iq_ref_FR_safe - iq_meas_FR
iq_tracking_RMSE_FL
iq_tracking_RMSE_FR
```

### Intervention metrics

```text
Iq_cut_FL = iq_driver_FL - iq_ref_FL_safe
Iq_cut_FR = iq_driver_FR - iq_ref_FR_safe
tc_active transition count
yaw_active transition count
safety_active transition count
```

---

## 9. Known behavior from testing

Based on recent test captures:

- The wiring from `safety_allocator` to q-current loops is working.
- The hysteresis version of `slip_controller` significantly reduces `tc_active` and `safety_active` chattering.
- Symmetric low-μ tests show good slip regulation near `0.15`.
- In symmetric low-μ tests, left/right force balance is very good and yaw remains near zero.
- Split-μ and stress tests remain bounded, but yaw damping is weaker than slip regulation.
- The current controller tracks smooth `iq_ref_safe` well.
- When references are switched aggressively, tracking error increases because the reference itself switches quickly.
- The current allocator does not support negative torque / regenerative braking.

---

## 10. Important implementation notes

### FL/FR signal mapping

The model uses some historical naming from earlier development. For clarity:

```text
FR:
    component: FR
    inverter: Trofazni invertor
    speed reference: nr
    measured q-current: iq / iq_meas_FR
    safe q-current reference: iq_ref_FR_safe

FL:
    component: FL
    inverter: Trofazni invertor1
    speed reference: nr1
    measured q-current: iq1 / iq_meas_FL
    safe q-current reference: iq_ref_FL_safe
```

### Recommended logging names

When exporting data, prefer these clearer names:

```text
iq_meas_FL
iq_meas_FR
id_meas_FL
id_meas_FR
Te_FL
Te_FR
Tload_FL
Tload_FR
iq_driver_FL
iq_driver_FR
iq_ref_FL_safe
iq_ref_FR_safe
Fx_FL
Fx_FR
slip_FL
slip_FR
yaw_rate
yaw_angle
muFL
muFR
tc_active
yaw_active
safety_active
```

### Current limitation of allocator

The safety allocator currently clips negative `iq` to zero. This means it is designed for traction reduction during acceleration, not active braking or regenerative yaw control.

Future allocator versions may add:

```text
iq_min < 0
regenerative braking support
active counter-yaw torque
anti-windup coupling to speed PI
```

---

## 11. Repository contents suggestion

Recommended repository structure:

```text
.
├── README.md
├── SMSM_bigP_2inv_controlled.tse
├── tests/
│   ├── symmetric_low_mu/
│   ├── split_mu_fl_low/
│   └── split_mu_fr_low/
├── scripts/
│   └── analyze_hil_capture.py
└── docs/
    └── model_notes.md
```

---

## 12. Summary

This model is a Typhoon HIL schematic for testing traction and yaw stability of a simplified front-wheel-drive electric vehicle with two independently controlled PMSM motors.

The key control idea is:

```text
speed controller requests torque/current
slip controller detects excessive wheel slip
yaw controller detects force/yaw imbalance
safety allocator reduces motor q-current references
FOC tracks the safe references
road model updates slip, tire forces, vehicle speed, and yaw
```

The model is useful for studying:

- traction loss on low-friction surfaces
- split-μ behavior
- independent left/right torque reduction
- yaw caused by unequal longitudinal forces
- interaction between wheel slip and vehicle yaw
- basic stability logic for electric front-wheel-drive vehicles
