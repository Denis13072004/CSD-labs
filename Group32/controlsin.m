
%Group 32 
%% Ball in the tube - cascade control
% Outer loop: position PD  ->  fan velocity reference
% Inner loop: velocity PI   ->  motor current command
% References are given in cm. The loop itself works in sensor VOLTS.
clear; close all; clc;

%sensor
dist_cm = [18.0 21.8 24.0 34.4 40.5 46.0 50.8 54.5 57.5 60.8 67.0 74.2 80.0 100.0];
volt_v  = [7.47 7.00 6.75 6.67 6.40 6.00 5.38 4.90 4.45 3.95 3.32 2.90 2.70 2.42];

d_fine = 18:0.1:100;
v_fine = interp1(dist_cm, volt_v, d_fine, 'pchip');   % decreasing with distance
cm_to_volt = @(d) interp1(d_fine, v_fine, min(max(d,18),100));
volt_to_cm = @(v) interp1(fliplr(v_fine), fliplr(d_fine), ...
                          min(max(v, v_fine(end)), v_fine(1)));

%% *********************************************************************
%  Initialization
%% *********************************************************************
mode    = 'step';     % 'constant', 'step' or 'sine'

Tcycle  = 0.01;
t_start1 = 7;
t_start2 = 12; % time to settle before the step / sine [s]

zc      = 50;         % centre position [cm from sensor]
z_step  = [40 60];    % step: from -> to [cm]
A       = 5;          % sine amplitude [cm]
f       = 0.15;       % sine frequency [Hz]

switch mode
    case 'constant', lengthExp = 15;
    case 'step',     lengthExp = t_start1 +t_start2+ 10;
    case 'sine',     lengthExp = t_start1 + max(4/f,10);
end

N0   = round(lengthExp/Tcycle);
time = (0:N0-1)'*Tcycle;

% Reference trajectory [cm]
switch mode
    case 'constant'
        reference = zc*ones(N0,1);
    case 'step'
        reference = zc*ones(N0,1);
        reference(time >=t_start1) = z_step(1);
        reference(time >= t_start2) = z_step(2);
    case 'sine'
        reference = zc*ones(N0,1);
        on = time >= t_start1;
        reference(on) = zc + A*sin(2*pi*f*(time(on)-t_start1));
end
ref_V  = cm_to_volt(reference);                   % reference in sensor volts
dref_V = [0; diff(ref_V)]/Tcycle;                 % used by the feedforward

% Operating point
v0 = 6.9;      % fan velocity [V]
u0 = 5.6;      % motor command [V]

% Outer loop: position PD
Kp_o = 0.7;
Ki_o = 0.05;    
Kd_o = 0.15;
N_o  = 25;
Kff = 0.2*strcmp(mode,'sine');      % velocity feedforward, sine only 



% Inner loop: velocity PI
Kp_i = 2.6;
Ki_i = 18.0;

% Limits
uMin = 0; uMax = 10;
vMin = 0; vMax = 10;

Data         = zeros(N0,2);    % [fan velocity (V), position (V)]
DataCommands = zeros(N0,1);
DataVref     = zeros(N0,1);

int_o = 0; int_i = 0; d_filt = 0; err_o_prev = 0;
late  = 0;
cond  = 1;
i     = 1;

openinout;

%% *********************************************************************
%  Real-time loop
%% *********************************************************************
while cond==1
    tic
    [in1,in2,in3,in4,in5,in6,in7,in8] = anain;

    % ---------------- CONTROL LAW ----------------
    v_meas = in1;                  % fan velocity [V]
    z_V    = in2;                  % position [V]

    % Outer loop (PD with filtered derivative)
    err_o = ref_V(i) - z_V;
    if i==1, z_prev = z_V; end
    d_filt = (d_filt - N_o*Kd_o*(z_V-z_prev))/(1+N_o*Tcycle);
    z_prev = z_V;

    v_unsat = v0 + Kp_o*err_o + int_o + d_filt + Kff*dref_V(i);
    v_ref   = min(max(v_unsat,vMin),vMax);
    % anti-windup: integrate if not saturated, or if the error unwinds
    if v_ref==v_unsat || err_o*(v_ref-v_unsat) > 0
        int_o = int_o + Ki_o*Tcycle*err_o;
    end
    % Inner loop (PI)
    err_i   = v_ref - v_meas;
    u_unsat = u0 + Kp_i*err_i + int_i;
    out1    = min(max(u_unsat,uMin),uMax);
    if out1==u_unsat || err_i*(out1-u_unsat) > 0
        int_i = int_i + Ki_i*Tcycle*err_i;
    end

    anaout(out1,0)
    % ---------------------------------------------

    % Store the measurements and commands
    Data(i,1)       = v_meas;
    Data(i,2)       = z_V;
    DataCommands(i) = out1;
    DataVref(i)     = v_ref;

    i = i+1;
    t = toc;
    if t > Tcycle
        late = late+1;             % printing inside the loop slows it down
    else
        while toc <= Tcycle
        end
    end
    if i == N0+1
        cond = 0;
    end
end

anaout(0,0);                       % stop the fan
closeinout;
if late > 0
    fprintf('Sampling time too small in %d cycles\n', late);
end

%% *********************************************************************
%  Save (step data is used by root_locus_design.m)
%% *********************************************************************
if strcmp(mode,'step')
    save('ball_step_data.mat','time','Data','DataVref','ref_V','t_start1','t_start2', ...
         'z_step','Tcycle','Kp_o','Ki_o','Kd_o','N_o');
end

%% *********************************************************************
%  Plots
%% *********************************************************************

s = tf('s');

K = -23.83;
tau = 0.2464;

G = K/(s*(tau*s+1));

u_exp = Data(:,1);

% Experimental output: ball position in cm
y_exp = volt_to_cm(Data(:,2));

% Choose operating point before the perturbation
idx0 = (time < 9) & (5 < time);

u0 = mean(u_exp(idx0));

% Remove operating point
du = u_exp - u0;

y_model = lsim(G,du,time)+ 60;


position_cm = volt_to_cm(Data(:,2));

figure('Color','w');
subplot(3,1,1);
plot(time,position_cm,'b',time,reference,'r--','LineWidth',1.2);
title('Ball position'); ylabel('Distance to sensor [cm]');
legend('Measured','Reference','Theorethical'); grid on;

subplot(3,1,2);
plot(time,Data(:,1),'b',time,DataVref,'r--','LineWidth',1.2);
title('Fan velocity'); ylabel('Velocity [V]');
legend('Measured','Reference'); grid on;

subplot(3,1,3);
plot(time,DataCommands,'b','LineWidth',1.2);
title('Motor command'); ylabel('Command [V]'); xlabel('Time [s]'); grid on;

%% Sine tracking performance (skips the first period)
if strcmp(mode,'sine')
    idx = time >= t_start1 + 1/f;
    tau = time(idx) - t_start1;
    M   = [sin(2*pi*f*tau) cos(2*pi*f*tau) ones(size(tau))];
    c   = M \ position_cm(idx);
    fprintf('f = %.2f Hz | gain = %.2f | phase = %.1f deg\n', ...
            f, hypot(c(1),c(2))/A, atan2d(c(2),c(1)));
end