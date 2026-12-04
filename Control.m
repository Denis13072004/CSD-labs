
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% CASCADE PID CONTROL - BALL AND FAN
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

clearvars -except Ts
close all;
clc;
% Points (Distance [cm], Tension [V]) lus approximativement sur la courbe
dist_cm = [18.0, 21.8, 24.0, 34.4, 40.5, 46.0, 50.8, 54.5, 57.5, 60.8, 67.0, 74.2, 80.0, 100.0];
volt_v  = [7.47, 7.00, 6.75, 6.67, 6.40, 6.00, 5.38, 4.90, 4.45, 3.95, 3.32, 2.90, 2.70, 2.42];

% Tri par tension croissante pour interp1
[volt_sorted, idx] = sort(volt_v);
dist_sorted = dist_cm(idx);

% Fonction de conversion tension -> distance (cm)
% 'pchip' évite les oscillations entre points tout en restant lisse ; 'extrap' évite les NaN hors bornes
tension_to_cm = @(v) interp1(volt_sorted, dist_sorted, v, 'pchip', 'extrap');

% Exemple d'utilisation dans ta boucle de contrôle :
% position_cm = tension_to_cm(in1);
%

%% 1. INITIALIZATION

openinout;

Ts = 0.01;
T_exp = 10;
N = round(T_exp/Ts);

time = (0:N-1)'*Ts;

% Data storage
Data = zeros(N,2);
DataCommands = zeros(N,1);

%% 2. OPERATING POINT
a = 1;
b = 0;
z0 = 7; 
v0 = 6.9;      % Fan velocity [V]

u0 = 5.6;%%v0/1.2 etait 5.6 ;   % Motor command [V]

%% 3. PID PARAMETERS

% Outer loop: Position PID
Kp_o = 1.45 ;    %1 45
Ki_o = 0.0; %0 85
Kd_o = 0.35; %0 35
N_o = 25;

% Inner loop: Velocity PI
Kp_i = 2.6; %2 60
Ki_i = 18.0; %18

%% 4. INITIALIZATION OF CONTROLLERS

int_o = 0;
int_i = 0;
d_filt = 0;
err_o_prev = 0;

%% 5. REFERENCE TRAJECTORY

 r_traj = z0*ones(N,1);

% Position step from 6 cm to 6 cm at t = 5 s
r_traj(round(5/Ts):end) = 7; %The vip line

%% 6. MOTOR LIMITS

uMin = 0;
uMax = 10;

vMin = 0;
vMax = 10;

%% 7. REAL-TIME CONTROL LOOP

tic;
DataVref = zeros(N,1);
for k = 1:N

    % Read sensors
    [in1,in2,in3,in4,in5,in6,in7,in8] = anain;

    % Sensor measurements
    v_meas = in1;
    z_meas = tension_to_cm(a*in2+ b);

    % Outer loop: Position PIDF
    err_o = r_traj(k) - z_meas;

    d_filt = (d_filt + N_o*Ts*Kd_o*...
        (err_o-err_o_prev)/Ts)/(1+N_o*Ts);

    dv_unsat = Kp_o*err_o + int_o + d_filt;

    v_ref = min(max(v0+dv_unsat,vMin),vMax);
    DataVref(k) = v_ref;
    
    if (v_ref == v0+dv_unsat) || ...
       (err_o*(v_ref-(v0+dv_unsat)) < 0)

        int_o = int_o + Ki_o*Ts*err_o;
    end

    err_o_prev = err_o;

    % Inner loop: Velocity PI
    err_i = v_ref-v_meas;

    du_unsat = Kp_i*err_i + int_i;

    u_cmd = min(max(u0+du_unsat,uMin),uMax);

    if (u_cmd == u0+du_unsat) || ...
       (err_i*(u_cmd-(u0+du_unsat)) < 0)

        int_i = int_i + Ki_i*Ts*err_i;
    end

    % Send motor command
    anaout(u_cmd,0);

    % Store data
    Data(k,1) = v_meas;
    Data(k,2) = z_meas;
    DataCommands(k,1) = u_cmd;

    % Maintain sampling period
    while toc < k*Ts
    end

end

%% 8. STOP MOTOR

anaout(0,0);
closeinout;
%% 9. PLOTS


figure;

subplot(3,1,1);
plot(time,Data(:,1));
hold on;
plot(time,r_traj,'r--');
ylabel('Position (cm)');
legend('Measured','Reference');
grid on;

subplot(3,1,2);
plot(time,Data(:,1),'b','LineWidth',1.2);
hold on;
plot(time,DataVref,'r--','LineWidth',1.2);
ylabel('Fan velocity (V)');
legend('Measured','Reference');
grid on;

subplot(3,1,3);
plot(time,DataCommands);
ylabel('Motor command (V)');
xlabel('Time (s)');
grid on;
disp('Experiment finished');
