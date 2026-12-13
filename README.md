# Buck Converter Control Design

MATLAB and Simulink project for buck converter state-space control, including pole placement, integral action, a full-order observer, LQR, and switching-level verification.

## Requirements

- MATLAB with Control System Toolbox
- Simulink

## Files

- `buck_params.m`: plant parameters, linear model, and controller gains
- `buck_state_feedback.m`: averaged-model state-feedback design and plots
- `build_buck_simulink.m`: builds the switching-level PWM model
- `run_buck_verification.m`: runs and compares controller configurations
- `Buck_Converter_*.slx`: supplied Simulink models
- `figure/*.png`: exported plots

## Run

In MATLAB, set the current folder to this repository. Run `buck_state_feedback.m` for the averaged-model design, or run `buck_params.m` followed by `run_buck_verification.m` for switching-level verification. The verification script builds `buck_switching_model.slx` if it does not exist.

Some model assumptions and results are documented in the MATLAB files; review and adapt the nominal parameters before using the designs.
