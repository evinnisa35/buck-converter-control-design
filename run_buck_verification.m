%% run_buck_verification.m
%  High-fidelity (switching-level) verification of all controllers.
%  1) loads parameters and gains, 2) builds the Simulink model if needed,
%  3) simulates each controller, 4) compares with the averaged linear model,
%  5) prints performance metrics and draws figures.
%
%  Requires: MATLAB, Simulink, Control System Toolbox.
clear; clc; close all;

buck_params;
mdl = 'buck_switching_model';
if ~exist([mdl '.slx'], 'file')
    build_buck_simulink;
end
load_system(mdl);

%% Controller configurations  {name, k1, k2, ki, Nr, use_obs}
cfg = {
  'Pole placement + N_r',     K_pp(1),  K_pp(2),  0,       Nr_pp,  0
  'Integral (K_a)',           Ka(1),    Ka(2),    -Ka(3),  0,      0
  'Integral + observer',      Ka(1),    Ka(2),    -Ka(3),  0,      1
  'LQR + N_r',                K_lqr(1), K_lqr(2), 0,       Nr_lqr, 0
};
nc = size(cfg,1);
res = struct([]);

for i = 1:nc
    k1 = cfg{i,2}; k2 = cfg{i,3}; ki = cfg{i,4}; Nr = cfg{i,5}; use_obs = cfg{i,6};
    fprintf('Simulating: %s ...\n', cfg{i,1});
    out = sim(mdl);
    res(i).name = cfg{i,1};
    res(i).vout = out.get('vout');
    res(i).iL   = out.get('iL_sw');
    res(i).d    = out.get('duty');
    res(i).iLe  = out.get('iL_est');
end
vref = out.get('vref');

%% Averaged linear model, same reference (pole placement + Nr) for comparison
t_lin = linspace(0, Tstop, 5001)';
r_lin = (Vref2 - VC0)*(t_lin >= t_ref);
sys_pp = ss(A - B*K_pp, B*Nr_pp, Cy, 0);
v_lin = VC0 + lsim(sys_pp, r_lin, t_lin);    % valid only until the load step

%% Metrics
fprintf('\n%-24s %9s %9s %9s %9s %9s %9s\n', 'Controller', 'OS[%]', 'ts[ms]', ...
    'V@11ms', 'V@17ms', 'V@25ms', 'ripple');
for i = 1:nc
    t = res(i).vout.Time;  v = res(i).vout.Data(:);
    [t, iu] = unique(t);  v = v(iu);           % variable-step logs can repeat time points
    % cycle-average with a moving window of one period (removes ripple)
    tu = (0:Ts/50:Tstop)';  vu = interp1(t, v, tu);
    va = movmean(vu, 50);
    idx = tu >= t_ref & tu < t_load;
    OS = (max(va(idx)) - Vref2)/(Vref2 - VC0)*100;
    err = abs(va - Vref2) > 0.02*(Vref2 - VC0);
    last = find(err & idx, 1, 'last');
    ts = (tu(last) - t_ref)*1e3;
    vAt = @(tt) va(find(tu >= tt, 1));
    win = tu > t_load - 1e-3 & tu < t_load;            % ripple before load step
    rip = max(vu(win)) - min(vu(win));
    fprintf('%-24s %9.2f %9.3f %9.4f %9.4f %9.4f %8.1fmV\n', res(i).name, OS, ts, ...
        vAt(11e-3), vAt(17e-3), vAt(Tstop - Ts), rip*1e3);
    res(i).va = va; res(i).tu = tu;
end

%% Figures
set(groot, 'defaultAxesFontSize', 11, 'defaultLineLineWidth', 1.3);
col = lines(nc);

figure('Name','Output voltage','Color','w');
plot(vref.Time*1e3, vref.Data(:), 'k--'); hold on;
for i = 1:nc
    plot(res(i).vout.Time*1e3, res(i).vout.Data(:), 'Color', col(i,:));
end
xline(t_load*1e3, ':', 'Load +20%'); xline(t_vin*1e3, ':', 'V_{in} 12\rightarrow11 V');
xlabel('Time [ms]'); ylabel('v_{out} [V]');
title(sprintf('Switching-level simulation, f_s = %.0f kHz', fs/1e3));
legend([{'Reference'}, {res.name}], 'Location', 'southeast'); grid on;

figure('Name','Averaged vs switching','Color','w');
plot(res(1).vout.Time*1e3, res(1).vout.Data(:), 'Color', [0.6 0.6 1]); hold on;
plot(res(1).tu*1e3, res(1).va, 'b');
plot(t_lin*1e3, v_lin, 'r--');
xlim([0 t_load*1e3]);
xlabel('Time [ms]'); ylabel('v_{out} [V]');
title('Pole placement + N_r: averaged linear model vs PWM switching model');
legend('Switching (instantaneous)', 'Switching (cycle average)', 'Averaged linear model', ...
       'Location', 'southeast'); grid on;

figure('Name','Inductor current and duty','Color','w');
subplot(2,1,1);
for i = 1:nc, plot(res(i).iL.Time*1e3, res(i).iL.Data(:), 'Color', col(i,:)); hold on; end
ylabel('i_L [A]'); title('Inductor current'); grid on; legend({res.name}, 'Location', 'best');
subplot(2,1,2);
for i = 1:nc, stairs(res(i).d.Time*1e3, res(i).d.Data(:), 'Color', col(i,:)); hold on; end
yline(dmax, 'k:'); yline(dmin, 'k:');
xlabel('Time [ms]'); ylabel('d [-]'); title('Applied duty ratio'); grid on;

figure('Name','Observer','Color','w');
plot(res(3).iL.Time*1e3, res(3).iL.Data(:), 'Color', [0.6 0.6 0.6]); hold on;
plot(res(3).iLe.Time*1e3, IL0 + res(3).iLe.Data(:), 'r');
xlabel('Time [ms]'); ylabel('i_L [A]');
title('Observer: actual (switching) vs estimated inductor current');
legend('Actual i_L', 'Estimated i_L', 'Location', 'best'); grid on;

figure('Name','Ripple zoom','Color','w');
subplot(2,1,1);
plot(res(2).vout.Time*1e3, res(2).vout.Data(:)); xlim([10 10.5]);
ylabel('v_{out} [V]'); title('Steady-state switching ripple (integral controller)'); grid on;
subplot(2,1,2);
plot(res(2).iL.Time*1e3, res(2).iL.Data(:)); xlim([10 10.5]);
xlabel('Time [ms]'); ylabel('i_L [A]'); grid on;
