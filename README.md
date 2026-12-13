# Buck Converter Control Design

**Project team:** Evin Nisa Terat and Hilal Zopluoğlu

MATLAB/Simulink control design for a buck converter. The project contains an averaged small-signal design and separate switching-level simulation models for pole placement, integral action, state observation, and LQR.

## Plant and assumptions

| Parameter | Value |
|---|---:|
| Nominal input voltage, `Vin0` | 12 V |
| Inductance, `Lind` | 1 mH |
| Capacitance, `Cap` | 100 µF |
| Nominal load, `R0` | 10 Ω |
| Nominal duty, `D0` | 0.5 |
| Switching frequency, `fs` | 20 kHz (**assumed in code; replace with the project value**) |
| Inductor series resistance, `rL` | 0 Ω (ideal inductor) |
| Capacitor ESR | 0 Ω / omitted |

The averaged state-space design assumes ideal CCM operation. The generated PWM verification model uses an ideal switch/diode, clamps inductor current at zero to allow discontinuous conduction, and omits capacitor ESR and other parasitics. Results from these two models should not be treated as identical.

The verification scenario commands the output from 6 V to 7 V at 2 ms, steps the load from 10 Ω to 8.33 Ω at 12 ms, and drops the input from 12 V to 11 V at 18 ms. Duty is limited to 0–0.95.

## Design targets

- Pole-placement pair: `-1500 ± 1500j rad/s` (continuous-time averaged model)
- Integral-action pole: `-5000 rad/s`
- Observer poles: `-7500 ± 7500j rad/s`
- LQR: `Q = I₂`, `R = 1`

These are design targets and settings from the source files; see `buck_params.m` and `buck_state_feedback.m` for calculations.

## Simulink model files

| File | Purpose | Used by `run_buck_verification.m`? |
|---|---|---|
| `Buck_Converter_High_Fidelity.slx` | Supplied standalone high-fidelity Simscape switching model. | No |
| `Buck_Converter_Integral.slx` | Supplied standalone Simscape model with integral control. | No |
| `Buck_Converter_LQR.slx` | Supplied standalone Simscape model with LQR control. | No |
| `Buck_Converter_Observer.slx` | Supplied standalone Simscape model with observer control. | No |
| `buck_switching_model.slx` | Generated PWM switching model used for the four-controller verification run. | **Yes**; built by `build_buck_simulink.m` when absent |

The four `Buck_Converter_*.slx` files are provided model artifacts; the verification script does not open or run them. It builds or loads the separate `buck_switching_model.slx` model.

## Code map and run instructions

- `buck_params.m`: parameters, averaged linear model, controller gains, and observer matrices.
- `buck_state_feedback.m`: averaged-model pole-placement design, tracking, integral extension, and figures.
- `build_buck_simulink.m`: builds the PWM switching model.
- `run_buck_verification.m`: configures and runs pole-placement, integral, integral + observer, and LQR controllers; prints metrics and plots responses.

Requirements: MATLAB, Simulink, and Control System Toolbox.

For switching-level verification, set the MATLAB current folder to this repository and run:

```matlab
run_buck_verification
```

The script clears the workspace, loads `buck_params.m`, builds `buck_switching_model.slx` if it is missing, and runs all four configurations. To build the model separately, run `buck_params` first and then `build_buck_simulink`.

## Results

The repository currently contains figure exports but no captured numeric log from `run_buck_verification.m`. The table below is intentionally marked pending instead of inferring measurements from unlabeled legacy plot images. Run the verification script to print the measured values. It reports overshoot and 2% settling time during the reference-only interval (2–12 ms); `Vout @ 17 ms` is 5 ms after the load step and before the input-voltage step at 18 ms.

| Controller | Overshoot (%) | Settling time (ms) | Vout @ 17 ms (V) |
|---|---:|---:|---:|
| Pole placement + `N_r` | Pending run | Pending run | Pending run |
| Integral (`K_a`) | Pending run | Pending run | Pending run |
| Integral + observer | Pending run | Pending run | Pending run |
| LQR + `N_r` | Pending run | Pending run | Pending run |

## Figures

### Integral controller: output tracking

The following legacy export shows the initial rise to 6 V and the later 7 V command at 10 ms. Its axes are seconds and volts; the original image has no title or axis labels.

![Output voltage response, startup and 6 V to 7 V command](figure/vout_reference_tracking.png)

### Integral controller: output and applied duty

![Integral controller output voltage](figure/vout_integral.png)

![Integral controller duty ratio](figure/duty_integral.png)

### Controller comparison exports

![Pole placement with reference feedforward](figure/vout_Nr_R8.png)

![Integral controller output response, R equals 8](figure/vout_integral_R8.png)

![LQR output response, R equals 30](figure/Vout_LQR_R30.png)

![LQR duty ratio, R equals 30](figure/duty_LQR_R30.png)

### Observer exports

![Observer output](figure/observer.png)

![Actual and estimated inductor current](figure/iL_observer.png)
