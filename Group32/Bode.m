clear; close all; clc;
s = tf('s');

Gv = 1.2/(0.15*s + 1);          
Gz = 3.4885/(s);      

Kp_o = 0.7; Ki_o = 0.05; Kd_o = 0.15; N_o = 25; Kff = 0.2;
Kp_i = 2.6; Ki_i = 18;

Ti = Gv;    

Cp = Kp_o;  if Ki_o ~= 0, Cp = Cp + Ki_o/s; end
Cd = Kd_o*N_o*s/(s + N_o);

L = (Cp + Cd)*Ti*Gz;                        % open loop
T = minreal((Cp + Kff*s)*Ti*Gz/(1 + L));    % reference -> position

figure; margin(L); grid on;
figure; bode(T); grid on; title('Closed loop: reference to position');
fprintf('Bandwidth = %.2f Hz\n', bandwidth(T)/(2*pi));