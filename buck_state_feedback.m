%% =====================================================================
%  BUCK CONVERTER CONTROL DESIGN
%  State-feedback pole placement (Ackermann's formula), reference
%  tracking with feedforward gain Nr, and integral-action extension.
%
%  Model : ideal CCM averaged small-signal model (NOT a switching model)
%  States: x = [iL_hat ; vC_hat]   (deviations from operating point)
%  Input : u = d_hat               (duty-ratio deviation)
%  Output: y = vC_hat
%
%  Required: MATLAB + Control System Toolbox
%            (ss, ctrb, obsv, acker, place, step, lsim, stepinfo)
%  Tested logic in R2021a+ style syntax (xline requires R2018b+).
%  =====================================================================
clear; clc; close all;

%% 1. System parameters
Vin = 12;          % input voltage            [V]
L   = 1e-3;        % inductance               [H]
C   = 100e-6;      % output capacitance       [F]
R   = 10;          % load resistance          [Ohm]
D   = 0.5;         % nominal duty ratio       [-]

Vout_nom = D*Vin;        % nominal output voltage   [V]
IL_nom   = Vout_nom/R;   % nominal inductor current [A]
fprintf('Operating point: Vout = %.3f V, IL = %.3f A\n', Vout_nom, IL_nom);

%% 2. State-space matrices (small-signal averaged model)
A  = [0, -1/L;
      1/C, -1/(R*C)];
B  = [Vin/L; 0];
Cy = [0 1];
Dy = 0;
sys_ol = ss(A, B, Cy, Dy);
n = size(A,1);
disp('A ='); disp(A); disp('B ='); disp(B);

%% 3. Open-loop eigenvalues
lam_ol = eig(A);
wn_ol  = sqrt(det(A));
zeta_ol = -trace(A)/(2*wn_ol);
disp('Open-loop eigenvalues:'); disp(lam_ol);
fprintf('Open-loop wn = %.1f rad/s, zeta = %.4f\n', wn_ol, zeta_ol);

%% 4. Controllability
Co = [B, A*B];                       % equals ctrb(A,B)
fprintf('rank(Co) = %d, det(Co) = %.4e\n', rank(Co), det(Co));
assert(rank(Co) == n, 'System is not controllable.');

%% 5. Observability
Ob = [Cy; Cy*A];                     % equals obsv(A,Cy)
fprintf('rank(Ob) = %d, det(Ob) = %.4e\n', rank(Ob), det(Ob));

%% 6. Desired closed-loop poles
p_des = [-1500+1500i, -1500-1500i];
alpha_coef = real(poly(p_des));      % [1 a1 a0] = [1 3000 4.5e6]
wn_cl   = sqrt(alpha_coef(3));
zeta_cl = alpha_coef(2)/(2*wn_cl);
fprintf('Desired polynomial: s^2 + %.0f s + %.4e\n', alpha_coef(2), alpha_coef(3));
fprintf('Desired wn = %.1f rad/s, zeta = %.4f\n', wn_cl, zeta_cl);

%% 7. Ackermann's formula (implemented step by step)
AB      = A*B;
A2      = A*A;
alphaA  = A2 + alpha_coef(2)*A + alpha_coef(3)*eye(n);
K_ack   = [0 1] / Co * alphaA;       % [0 1]*inv(Co)*alpha(A)
disp('A^2 ='); disp(A2);
disp('alpha(A) ='); disp(alphaA);
disp('inv(Co) ='); disp(inv(Co));
disp('K (Ackermann, manual) ='); disp(K_ack);

%% 8. Verification with acker() and place()
K_acker = acker(A, B, p_des);
K_place = place(A, B, p_des);
disp('K (acker) ='); disp(K_acker);
disp('K (place) ='); disp(K_place);
fprintf('max |K_ack - K_place| = %.3e\n', max(abs(K_ack - K_place)));
K = K_ack;

%% 9. Closed-loop matrix
Acl = A - B*K;
disp('Acl = A - B*K ='); disp(Acl);

%% 10. Closed-loop eigenvalues
lam_cl = eig(Acl);
disp('Closed-loop eigenvalues:'); disp(lam_cl);
disp('Closed-loop characteristic polynomial:'); disp(poly(Acl));

%% 11. Reference (feedforward) gain Nr
%  Steady state: 0 = Acl*x_ss + B*Nr*r ,  y_ss = Cy*x_ss = r
Nr = -1/(Cy/Acl*B);
fprintf('Nr = %.6f\n', Nr);
sys_cl = ss(Acl, B*Nr, Cy, 0);
fprintf('DC gain of closed loop (r -> y) = %.6f\n', dcgain(sys_cl));

%% 12. Open-loop vs closed-loop step (1 V output change)
t = linspace(0, 12e-3, 6001)';
d_ol = 1/Vin;                                    % duty step giving +1 V
y_ol = lsim(sys_ol, d_ol*ones(size(t)), t);
y_cl = lsim(sys_cl, ones(size(t)), t);
info_ol = stepinfo(y_ol, t, 1, 'SettlingTimeThreshold', 0.02);
info_cl = stepinfo(y_cl, t, 1, 'SettlingTimeThreshold', 0.02);

%% 13. Reference tracking 6 V -> 7 V (step at t0 = 1 ms)
t0 = 1e-3;
r_hat = 1.0*(t >= t0);                           % reference deviation [V]
sys_track = ss(Acl, B*Nr, [Cy; -K; eye(n)], [0; Nr; zeros(n,1)]);
yy = lsim(sys_track, r_hat, t);
vC_hat = yy(:,1);  d_hat = yy(:,2);  iL_hat = yy(:,3);
vout   = Vout_nom + vC_hat;
iL     = IL_nom   + iL_hat;
D_tot  = D + d_hat;

%% 14. Duty-ratio feasibility check
fprintf('D_total range: [%.4f, %.4f]\n', min(D_tot), max(D_tot));
if all(D_tot >= 0 & D_tot <= 1)
    disp('Duty ratio stays within physical limits 0 <= D <= 1.');
else
    disp('WARNING: duty ratio saturates - linear result is not valid.');
end
fprintf('Final duty ratio = %.4f (ideal 7/12 = %.4f)\n', D_tot(end), 7/Vin);
fprintf('Peak inductor current = %.4f A\n', max(iL));

%% 15. Performance summary
fprintf('\n%-22s %12s %12s\n', 'Metric', 'Open loop', 'Closed loop');
fprintf('%-22s %12.3f %12.3f\n', 'Rise time [ms]',     1e3*info_ol.RiseTime,     1e3*info_cl.RiseTime);
fprintf('%-22s %12.3f %12.3f\n', 'Settling 2%% [ms]',  1e3*info_ol.SettlingTime, 1e3*info_cl.SettlingTime);
fprintf('%-22s %12.2f %12.2f\n', 'Overshoot [%%]',     info_ol.Overshoot,        info_cl.Overshoot);
fprintf('%-22s %12.4f %12.4f\n', 'Peak value [V]',     info_ol.Peak,             info_cl.Peak);

%% 16. Extension: integral action (robust zero steady-state error)
%  xi_dot = r - y ;  u = -Kx*x + ki*xi
Aa = [A, zeros(n,1); -Cy, 0];
Ba = [B; 0];
p_aug = [p_des, -5000];   % same third pole as in the report
Ka = acker(Aa, Ba, p_aug);
Kx = Ka(1:2);  ki = -Ka(3);
fprintf('\nIntegral design: Kx = [%.4f %.4f], ki = %.4f\n', Kx(1), Kx(2), ki);
disp('Augmented closed-loop eigenvalues:'); disp(eig(Aa - Ba*Ka));

% Load-current disturbance io (A) drawn from the output node
E  = [0; -1/C];
Ea = [E; 0];
w  = 0.1*(t >= 6e-3);                            % 0.1 A load step at 6 ms
sysN = ss(Acl, [B*Nr, E], [Cy; -K], [0 0; Nr 0]);
sysI = ss(Aa - Ba*Ka, [[0;0;1], Ea], [Cy 0; -Ka], zeros(2,2));
yN = lsim(sysN, [r_hat, w], t);
yI = lsim(sysI, [r_hat, w], t);
fprintf('Final Vout, Nr only     : %.4f V\n', Vout_nom + yN(end,1));
fprintf('Final Vout, with integral: %.4f V\n', Vout_nom + yI(end,1));

%% ===================== FIGURES =====================
set(groot, 'defaultAxesFontSize', 11, 'defaultLineLineWidth', 1.6);

% Figure 1: pole locations
figure('Name','Pole map','Color','w');
plot(real(lam_ol), imag(lam_ol), 'bx', 'MarkerSize', 12, 'LineWidth', 2); hold on;
plot(real(lam_cl), imag(lam_cl), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
xline(0, 'k--'); yline(0, 'k:');
xlabel('Real axis [s^{-1}]'); ylabel('Imaginary axis [rad/s]');
title('Open-loop vs closed-loop pole locations');
legend('Open-loop poles (A)', 'Closed-loop poles (A-BK)', 'Location', 'best');
grid on; xlim([-2500 500]);

% Figure 2: step responses (1 V output change)
figure('Name','Step responses','Color','w');
plot(t*1e3, y_ol, 'b', t*1e3, y_cl, 'r');
yline(1, 'k--');
xlabel('Time [ms]'); ylabel('\Delta v_{out} [V]');
title('Open-loop vs closed-loop response to a 1 V output change');
legend('Open loop (\Delta d = 1/12)', 'Closed loop (r = 1 V)', 'Reference', 'Location', 'best');
grid on;

% Figure 3: tracking 6 V -> 7 V
figure('Name','Tracking','Color','w');
subplot(2,1,1);
plot(t*1e3, Vout_nom + r_hat, 'k--', t*1e3, vout, 'r');
ylabel('v_{out} [V]'); title('Output voltage tracking: 6 V \rightarrow 7 V');
legend('Reference', 'Output voltage', 'Location', 'southeast'); grid on; ylim([5.8 7.2]);
subplot(2,1,2);
plot(t*1e3, iL, 'b');
xlabel('Time [ms]'); ylabel('i_L [A]'); title('Inductor current'); grid on;

% Figure 4: duty ratio
figure('Name','Duty ratio','Color','w');
plot(t*1e3, D_tot, 'm'); hold on;
yline(7/Vin, 'k--'); yline(D, 'k:');
xlabel('Time [ms]'); ylabel('D_{total} = D + \Delta d [-]');
title('Total duty ratio during the 6 V \rightarrow 7 V reference change');
legend('D_{total}', 'Ideal final value 7/12', 'Nominal D = 0.5', 'Location', 'best');
grid on;

% Figure 5: disturbance rejection (Nr vs integral action)
figure('Name','Disturbance rejection','Color','w');
plot(t*1e3, Vout_nom + yN(:,1), 'r', t*1e3, Vout_nom + yI(:,1), 'b'); hold on;
plot(t*1e3, Vout_nom + r_hat, 'k--');
xline(6, 'k:', '0.1 A load step');
xlabel('Time [ms]'); ylabel('v_{out} [V]');
title('Reference step at 1 ms and 0.1 A load step at 6 ms');
legend('State feedback + N_r', 'State feedback + integral action', 'Reference', 'Location', 'southeast');
grid on;
