
clear; close all; clc;


dist_cm = [18.0 21.8 24.0 34.4 40.5 46.0 50.8 54.5 57.5 60.8 67.0 74.2 80.0 100.0];
volt_v  = [7.47 7.00 6.75 6.67 6.40 6.00 5.38 4.90 4.45 3.95 3.32 2.90 2.70 2.42];

d_fine = 18:0.1:100;
v_fine = interp1(dist_cm, volt_v, d_fine, 'pchip');   % decreasing with distance
cm_to_volt = @(d) interp1(d_fine, v_fine, min(max(d,18),100));
volt_to_cm = @(v) interp1(fliplr(v_fine), fliplr(d_fine), ...
                          min(max(v, v_fine(end)), v_fine(1)));


Tcycle  = 0.01;
t_start1 = 7;
t_start2 = 12; % time to settle before the step / sine [s]

zc      = 50;         % centre position [cm from sensor]
z_step  = [40 60];    % step: from -> to [cm]
A       = 5;          % sine amplitude [cm]
f       = 0.15;       % sine frequency [Hz]

lengthExp = 15;


N0   = round(lengthExp/Tcycle);
time = (0:N0-1)'*Tcycle;


reference = zc*ones(N0,1);
   

ref_V  = cm_to_volt(reference);                   % reference in sensor volts
dref_V = [0; diff(ref_V)]/Tcycle;                 % used by the feedforward


v0 = 6.9;      % fan velocity [V]
u0 = 5.6;      % motor command [V]

% Outer loop: position PD
Kp_o = 0.7;
Ki_o = 0.05;    
Kd_o = 0.15;
N_o  = 25;


Kp_i = 2.6;
Ki_i = 18.0;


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


    v_meas = in1;                  % fan velocity [V]
    z_V    = in2;                  % position [V]

    % Outer loop (PD with filtered derivative)
    err_o = ref_V(i) - z_V;
    if i==1, z_prev = z_V; end
    d_filt = (d_filt - N_o*Kd_o*(z_V-z_prev))/(1+N_o*Tcycle);
    z_prev = z_V;

    v_unsat = v0 + Kp_o*err_o + int_o + d_filt;
    v_ref   = min(max(v_unsat,vMin),vMax);
    % anti-windup: integrate if not saturated, or if the error unwinds
    if v_ref==v_unsat || err_o*(v_ref-v_unsat) > 0
        int_o = int_o + Ki_o*Tcycle*err_o;
    end

    i_sw = round(8/Tcycle)+1;                  % position loop off after 8 s
if i == i_sw
    v_hold = mean(Data(i-200:i-1,1));
end
if i >= i_sw
    v_ref = v_hold + 0.5*(time(i)>=9 && time(i)<9.5);
end
    

    err_i   = v_ref - v_meas;
    u_unsat = u0 + Kp_i*err_i + int_i;
    out1    = min(max(u_unsat,uMin),uMax);
    if out1==u_unsat || err_i*(out1-u_unsat) > 0
        int_i = int_i + Ki_i*Tcycle*err_i;
    end
   
    anaout(out1,0)
  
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

position_cm = volt_to_cm(Data(:,2));

s = tf('s');

K = -23.83;
tau = 0.2464;

G = K/(s*(tau*s+1));

u_exp = Data(:,1);

% Experimental output: ball position in cm
y_exp = volt_to_cm(Data(:,2));

% Choose operating point before the perturbation
idx0 = (time < 7) & (5 < time);

u0 = mean(u_exp(idx0));

% Remove operating point
du = u_exp - u0;
G
y0_exp = mean(position_cm(time >= 5 & time < 7));
y_model = lsim(G,du,time) + 72;




figure('Color','w');
subplot(3,1,1);
plot(time,position_cm,'b',time,reference,'r--',time,y_model,'g','LineWidth',1.2);
title('Ball position'); ylabel('Distance to sensor [cm]');
legend('Measured','Reference','Theorethical'); grid on;

subplot(3,1,2);
plot(time,Data(:,1),'b',time,DataVref,'r--','LineWidth',1.2);
title('Fan velocity'); ylabel('Velocity [V]');
legend('Measured','Reference'); grid on;

subplot(3,1,3);
plot(time,DataCommands,'b','LineWidth',1.2);
title('Motor command'); ylabel('Command [V]'); xlabel('Time [s]'); grid on;

