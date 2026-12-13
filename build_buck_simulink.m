%% build_buck_simulink.m
%  Builds "buck_switching_model.slx": a switching-level (PWM) buck converter
%  with an ideal switch and diode, closed by a sampled (discrete) state-feedback
%  controller. One generic controller structure covers all designs:
%
%     d_hat = -k1*x1 - k2*x2 + ki*z + Nr*r_hat ,   d = sat(D0 + d_hat)
%     x = measured [iL-IL0 ; vC-VC0]  (use_obs = 0)
%       = observer estimate           (use_obs = 1)
%     z = discrete integral of (r_hat - y_hat)
%
%  Plant (NOT averaged):  q(t) = 1 if d > sawtooth(t), else 0
%     diL/dt = (q*Vin - vC - rL*iL)/L ,  iL >= 0 (diode blocks reverse current -> DCM)
%     dvC/dt = (iL - vC/R)/C
%
%  Requires: Simulink (no Simscape needed). Run buck_params.m first.

mdl = 'buck_switching_model';
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl); open_system(mdl);

set_param(mdl, 'Solver', 'ode23tb', 'StopTime', 'Tstop', ...
    'MaxStep', 'Ts/100', 'RelTol', '1e-4', ...
    'SolverMode', 'SingleTasking', 'ReturnWorkspaceOutputs', 'on');

% helper: add a block at grid position (col,row)
P = @(c,r) [40+150*c, 40+80*r, 40+150*c+90, 40+80*r+40];
add = @(lib, name, c, r, varargin) add_block(lib, [mdl '/' name], ...
    'Position', P(c,r), varargin{:});
con = @(a, b) add_line(mdl, a, b, 'autorouting', 'on');

%% ---------------- SOURCES ----------------
add('simulink/Sources/Step', 'Vin',  0, 0, 'Time','t_vin',  'Before','Vin0','After','Vin2');
add('simulink/Sources/Step', 'Rload',0, 1, 'Time','t_load', 'Before','R0',  'After','R2');
add('simulink/Sources/Step', 'Vref', 0, 6, 'Time','t_ref',  'Before','VC0', 'After','Vref2');
add('simulink/Sources/Repeating Sequence', 'Sawtooth', 0, 3, ...
    'rep_seq_t','[0 Ts]', 'rep_seq_y','[0 1]');

%% ---------------- PWM ----------------
add('simulink/Logic and Bit Operations/Relational Operator', 'PWM', 1, 3, 'Operator','>');
add('simulink/Signal Attributes/Data Type Conversion', 'q', 2, 3, 'OutDataTypeStr','double');
con('PWM/1', 'q/1');
con('Sawtooth/1', 'PWM/2');

%% ---------------- PLANT (switching) ----------------
add('simulink/Signal Routing/Mux', 'MuxL', 3, 1, 'Inputs','4');
add('simulink/User-Defined Functions/Fcn', 'diL_dt', 4, 1, ...
    'Expr','(u(1)*u(2) - u(3) - rL*u(4))/Lind');
add('simulink/Continuous/Integrator', 'iL', 5, 1, ...
    'InitialCondition','IL0', 'LimitOutput','on', ...
    'LowerSaturationLimit','0', 'UpperSaturationLimit','inf');
add('simulink/Signal Routing/Mux', 'MuxC', 3, 2, 'Inputs','3');
add('simulink/User-Defined Functions/Fcn', 'dvC_dt', 4, 2, ...
    'Expr','(u(1) - u(2)/u(3))/Cap');
add('simulink/Continuous/Integrator', 'vC', 5, 2, 'InitialCondition','VC0');

con('q/1',     'MuxL/1');
con('Vin/1',   'MuxL/2');
con('vC/1',    'MuxL/3');
con('iL/1',    'MuxL/4');
con('MuxL/1',  'diL_dt/1');
con('diL_dt/1','iL/1');
con('iL/1',    'MuxC/1');
con('vC/1',    'MuxC/2');
con('Rload/1', 'MuxC/3');
con('MuxC/1',  'dvC_dt/1');
con('dvC_dt/1','vC/1');

%% ---------------- SAMPLING (ADC) ----------------
add('simulink/Discrete/Zero-Order Hold', 'ADC_iL', 6, 4, 'SampleTime','[Ts Ts*samp_off]');
add('simulink/Discrete/Zero-Order Hold', 'ADC_vC', 6, 5, 'SampleTime','[Ts Ts*samp_off]');
con('iL/1', 'ADC_iL/1');
con('vC/1', 'ADC_vC/1');

%% ---------------- DEVIATIONS ----------------
add('simulink/Sources/Constant', 'IL0c', 6, 3, 'Value','IL0');
add('simulink/Sources/Constant', 'VC0c', 6, 6, 'Value','VC0');
add('simulink/Math Operations/Sum', 'x1_meas', 7, 4, 'Inputs','+-');
add('simulink/Math Operations/Sum', 'y_hat',   7, 5, 'Inputs','+-');
add('simulink/Math Operations/Sum', 'r_hat',   1, 6, 'Inputs','+-');
con('ADC_iL/1', 'x1_meas/1');  con('IL0c/1', 'x1_meas/2');
con('ADC_vC/1', 'y_hat/1');    con('VC0c/1', 'y_hat/2');
con('Vref/1',   'r_hat/1');    con('VC0c/1', 'r_hat/2');

%% ---------------- OBSERVER ----------------
add('simulink/Signal Routing/Mux', 'MuxObs', 8, 7, 'Inputs','2');
add('simulink/Continuous/State-Space', 'Observer', 9, 7, ...
    'A','Aobs', 'B','Bobs', 'C','Cobs', 'D','Dobs', 'X0','[0;0]');
add('simulink/Signal Routing/Demux', 'DemuxObs', 10, 7, 'Outputs','2');
con('MuxObs/1',   'Observer/1');
con('Observer/1', 'DemuxObs/1');
con('y_hat/1',    'MuxObs/2');

%% ---------------- STATE SELECTION ----------------
add('simulink/Sources/Constant', 'use_obs_c', 8, 5, 'Value','use_obs');
add('simulink/Signal Routing/Switch', 'Sel_x1', 9, 4, 'Criteria','u2 > Threshold', 'Threshold','0.5');
add('simulink/Signal Routing/Switch', 'Sel_x2', 9, 5, 'Criteria','u2 > Threshold', 'Threshold','0.5');
add('simulink/Discrete/Zero-Order Hold', 'S_x1e', 10, 8, 'SampleTime','[Ts Ts*samp_off]');
add('simulink/Discrete/Zero-Order Hold', 'S_x2e', 10, 9, 'SampleTime','[Ts Ts*samp_off]');
con('DemuxObs/1', 'S_x1e/1');   con('DemuxObs/2', 'S_x2e/1');
con('S_x1e/1', 'Sel_x1/1');  con('use_obs_c/1', 'Sel_x1/2');  con('x1_meas/1', 'Sel_x1/3');
con('S_x2e/1', 'Sel_x2/1');  con('use_obs_c/1', 'Sel_x2/2');  con('y_hat/1',   'Sel_x2/3');

%% ---------------- INTEGRATOR ----------------
add('simulink/Math Operations/Sum', 'e', 2, 7, 'Inputs','+-');
add('simulink/Discrete/Discrete-Time Integrator', 'z', 3, 7, ...
    'gainval','1', 'SampleTime','Ts', 'InitialCondition','0', ...
    'LimitOutput','on', 'UpperSaturationLimit','zmax', 'LowerSaturationLimit','-zmax');
add('simulink/Discrete/Zero-Order Hold', 'S_r', 2, 6, 'SampleTime','[Ts Ts*samp_off]');
con('r_hat/1', 'S_r/1');
con('S_r/1',   'e/1');
con('y_hat/1', 'e/2');
con('e/1',     'z/1');

%% ---------------- CONTROL LAW ----------------
add('simulink/Math Operations/Gain', 'k1', 10, 4, 'Gain','k1');
add('simulink/Math Operations/Gain', 'k2', 10, 5, 'Gain','k2');
add('simulink/Math Operations/Gain', 'ki', 4, 7, 'Gain','ki');
add('simulink/Math Operations/Gain', 'Nr', 4, 6, 'Gain','Nr');
add('simulink/Math Operations/Sum', 'd_hat', 11, 5, 'Inputs','--++');
add('simulink/Sources/Constant', 'D0c', 11, 3, 'Value','D0');
add('simulink/Math Operations/Sum', 'd_sum', 12, 4, 'Inputs','++');
add('simulink/Discontinuities/Saturation', 'Dsat', 13, 4, 'UpperLimit','dmax', 'LowerLimit','dmin');
% duty is updated at the start of each switching period (one-sample delay, like a real DPWM)
add('simulink/Discrete/Zero-Order Hold', 'DPWM_update', 14, 4, 'SampleTime','[Ts 0]');

con('Sel_x1/1', 'k1/1');   con('Sel_x2/1', 'k2/1');
con('z/1',      'ki/1');   con('S_r/1',    'Nr/1');
con('k1/1', 'd_hat/1');    con('k2/1', 'd_hat/2');
con('ki/1', 'd_hat/3');    con('Nr/1', 'd_hat/4');
con('d_hat/1', 'd_sum/1'); con('D0c/1', 'd_sum/2');
con('d_sum/1', 'Dsat/1');
con('Dsat/1',  'DPWM_update/1');
con('DPWM_update/1', 'PWM/1');

% observer input = applied duty deviation (after saturation)
add('simulink/Math Operations/Sum', 'u_applied', 13, 7, 'Inputs','+-');
con('DPWM_update/1', 'u_applied/1');
con('D0c/1',         'u_applied/2');
con('u_applied/1',   'MuxObs/1');

%% ---------------- LOGGING ----------------
tw = @(name, var, c, r) add('simulink/Sinks/To Workspace', name, c, r, ...
    'VariableName', var, 'SaveFormat', 'Timeseries');
tw('log_vout', 'vout',   6, 0);
tw('log_iL',   'iL_sw',  6, 1);
tw('log_d',    'duty',  15, 4);
tw('log_ref',  'vref',   1, 8);
tw('log_iLe',  'iL_est',11, 8);
con('vC/1',   'log_vout/1');
con('iL/1',   'log_iL/1');
con('DPWM_update/1', 'log_d/1');
con('Vref/1', 'log_ref/1');
con('DemuxObs/1', 'log_iLe/1');

add('simulink/Sinks/Scope', 'Scope_vout', 7, 0);
con('vC/1', 'Scope_vout/1');

try
    Simulink.BlockDiagram.arrangeSystem(mdl);
catch
    % older releases: keep the grid layout
end
save_system(mdl);
fprintf('Model %s.slx created.\n', mdl);
