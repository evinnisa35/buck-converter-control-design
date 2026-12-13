%% buck_params.m
%  Parameters and controller gains for the switching-level Simulink model.
%  Run this first (or let run_buck_verification.m call it).
%  Requires: MATLAB + Control System Toolbox (acker, place, lqr).

%% Plant parameters (same as the report)
Vin0 = 12;        % nominal input voltage      [V]
Lind = 1e-3;      % inductance (named Lind so it does not clash with observer gain) [H]
Cap  = 100e-6;    % output capacitance          [F]
R0   = 10;        % nominal load resistance     [Ohm]
D0   = 0.5;       % nominal duty ratio          [-]
rL   = 0;         % inductor DCR [Ohm]  (set e.g. 0.05 for a parasitic test)

VC0 = D0*Vin0;    % operating-point output voltage [V]
IL0 = VC0/R0;     % operating-point inductor current [A]

%% Switching / sampling
fs = 20e3;        % switching frequency [Hz]  <-- ASSUMED, replace with your value
Ts = 1/fs;        % switching period = controller sample time [s]
samp_off = 0.25;  % sampling instant as a fraction of Ts (0.25 ~ mid on-time,
                  % where the sampled iL is close to its average value)
dmin = 0;  dmax = 0.95;   % duty-ratio limits

%% Test scenario
t_ref  = 2e-3;   Vref2 = 7;          % reference step 6 V -> 7 V
t_load = 12e-3;  R2    = R0/1.2;     % +20 % load current step (10 -> 8.33 Ohm)
t_vin  = 18e-3;  Vin2  = 11;         % input-voltage drop 12 V -> 11 V
Tstop  = 25e-3;
zmax   = 0.01;                       % integrator clamp (simple anti-windup)

%% Small-signal model
A  = [0, -1/Lind; 1/Cap, -1/(R0*Cap)];
B  = [Vin0/Lind; 0];
Cy = [0 1];

%% Gains (recomputed here; compare with your hand calculations)
K_pp = acker(A, B, [-1500+1500i, -1500-1500i]);
Nr_pp = -1/(Cy/(A - B*K_pp)*B);

Aa = [A, zeros(2,1); -Cy, 0];  Ba = [B; 0];
Ka = acker(Aa, Ba, [-1500+1500i, -1500-1500i, -5000]);

Lobs = place(A', Cy', [-7500+7500i, -7500-7500i])';

K_lqr = lqr(A, B, eye(2), 1);
Nr_lqr = -1/(Cy/(A - B*K_lqr)*B);

% Observer as a State-Space block: inputs [u_hat; y_hat], outputs x_est
Aobs = A - Lobs*Cy;
Bobs = [B, Lobs];
Cobs = eye(2);
Dobs = zeros(2,2);

fprintf('K_pp  = [%.6f %.6f], Nr_pp  = %.6f\n', K_pp, Nr_pp);
fprintf('Ka    = [%.6f %.6f %.4f]\n', Ka);
fprintf('Lobs  = [%.1f ; %.1f]\n', Lobs);
fprintf('K_lqr = [%.6f %.6f], Nr_lqr = %.6f\n', K_lqr, Nr_lqr);

%% Default controller settings (overwritten by run_buck_verification.m)
k1 = K_pp(1); k2 = K_pp(2); ki = 0; Nr = Nr_pp; use_obs = 0;
for Rw = [1 10 30 100]
    K2  = lqr(A, B, eye(2), Rw);
    Nr2 = -1/(Cy/(A - B*K2)*B);
    p   = eig(A - B*K2);
    fprintf('R=%4d  K=[%.4f %.4f]  Nr=%.4f  |p|=%.0f rad/s\n', Rw, K2, Nr2, abs(p(1)));
end
