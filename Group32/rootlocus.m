%% Ball in the tube - root locus design of the position loop
% 1) Run ball_cascade_control.m with mode = 'step' and a stable controller.
% 2) Run this script. It identifies the model, then draws the root locus.
%
% Physics (Newton + drag, linearised around hovering):
%    Z(s)/V(s) = K / ( s (tau s + 1) )        theory: tau = v_air/(2 g)
%    Z = position [sensor V], V = fan velocity [V]
clear; close all; clc;
load('ball_step_data.mat');

%% Data around the step, as deviations from the settled values
before = time >= t_start1-1 & time < t_start1;
use    = time >= t_start1-Tcycle;
t      = time(use) - time(find(use,1));

dr    = ref_V(use)    - mean(ref_V(before));
dz    = Data(use,2)   - mean(Data(before,2));
dv    = Data(use,1)   - mean(Data(before,1));
dvref = DataVref(use) - mean(DataVref(before));

%% Identify the inner loop: Vref -> V  (first order, unit gain)
J_i   = @(p) sum((dv - lsim(tf(1,[exp(p) 1]),dvref,t)).^2);
tau_i = exp(fminsearch(J_i, log(0.1)));
Ti    = tf(1,[tau_i 1]);

%% Identify the ball: fit the simulated CLOSED loop to the measured one
s = tf('s');
C = Kp_o + Kd_o*N_o*s/(s+N_o);
if Ki_o > 0, C = C + Ki_o/s; end

J_o = @(p) closedLoopCost(p, C, Ti, dr, dz, t);
p   = fminsearch(J_o, log([1 0.3]), optimset('MaxFunEvals',2000,'MaxIter',2000));
K   = exp(p(1));
tau = exp(p(2));
G   = K/(s*(tau*s+1));

fprintf('Inner loop: tau_i = %.3f s\n', tau_i);
fprintf('Ball model: K = %.3f, tau = %.3f s\n', K, tau);

%% Validation
figure('Color','w');
plot(t,dz,'b',t,lsim(feedback(C*Ti*G,1),dr,t),'r--',t,dr,'k:','LineWidth',1.2);
title('Model validation (closed-loop step)'); xlabel('Time [s]');
ylabel('Position deviation [V]'); legend('Measured','Model','Reference'); grid on;

%% Specifications
step_cm  = abs(diff(z_step));
Mp       = 1/step_cm;                          % 1 cm max overshoot
zeta_min = -log(Mp)/sqrt(pi^2+log(Mp)^2);
ts_max   = 2;                                  % settling time [s]
sigma    = 4/ts_max;

%% Root locus (the varying gain is Kp)
Td = Kd_o/Kp_o;                    % places the PD zero: change it to reshape
Cn = 1 + Td*N_o*s/(s+N_o);
L  = Cn*Ti*G;

figure('Color','w');
rlocus(L); hold on;
sgrid(zeta_min,[]);
yl = ylim;
plot([-sigma -sigma],yl,'k--');
title(sprintf('Root locus of the position loop (zeta > %.2f, Re < -%.1f)', ...
      zeta_min, sigma));

%% Choose the gain
Kp_new = 0.8;                     % <-- change this
% [Kp_new, poles] = rlocfind(L);   % or uncomment to click on the locus

cl = rlocus(L, Kp_new);
plot(real(cl), imag(cl), 'rs', 'MarkerSize', 9, 'LineWidth', 2);

%% Check the result (zeros change the overshoot, so always simulate)
T    = feedback(Kp_new*L,1);
info = stepinfo(T);
fprintf('Kp = %.2f, Kd = %.2f\n', Kp_new, Kp_new*Td);
fprintf('Overshoot = %.2f cm, settling time (2%%) = %.2f s\n', ...
        info.Overshoot/100*step_cm, info.SettlingTime);
fprintf('Suggested feedforward for the sine: Kff = %.2f\n', 1/K);

figure('Color','w');
[y,ty] = step(T,5);
plot(ty, step_cm*y, 'b', 'LineWidth', 1.2); grid on;
title('Predicted closed-loop step'); xlabel('Time [s]');
ylabel('Position change [cm]');

%% Local function
function J = closedLoopCost(p, C, Ti, dr, dz, t)
    s  = tf('s');
    G  = exp(p(1))/(s*(exp(p(2))*s+1));
    zh = lsim(feedback(C*Ti*G,1), dr, t);
    J  = sum((dz - zh).^2);
    if ~isfinite(J), J = 1e12; end
end