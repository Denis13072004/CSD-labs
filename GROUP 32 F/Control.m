

clearvars -except Ts

%% variables

% Linear interpolation for the infrared sensor due to non lineraity in
% voltage output w.r.t measured distance

dist_cm = [18.0, 21.8, 24.0, 34.4, 40.5, 46.0, 50.8, 54.5, 57.5, 60.8, 67.0, 74.2, 80.0, 100.0];
volt_v  = [7.47, 7.00, 6.75, 6.67, 6.40, 6.00, 5.38, 4.90, 4.45, 3.95, 3.32, 2.90, 2.70, 2.42]; 
tension_to_cm = @(v) interp1(volt_v, dist_cm, v, 'pchip', 'extrap');

Ts = 0.01;
T_exp = 10;
N = round(T_exp/Ts);
time = (0:N-1)'*Ts;
Data = zeros(N,2);
DataCommands = zeros(N,1);
Datavfanref = zeros(N,1);

%% operating point definition (found via experimental testing)

z0 = 50; % reference position (cm)
vfan_0 = 6.9;  % reference fan speed (V) - speed at witch the ball recieves no acceleration (approx.) 
u0 = 5.6; % reference motor speed (V) - motor command to get reference fan speed

%% control loop (cascade)

Kp_o = 1.45 ;   % outer loop
Ki_o = 0.0; 
Kd_o = 0.35; 
N_o = 25; % filter coeficient for our derivative action 

Kp_i = 2.6;  % inner loop
Ki_i = 18.0; 

int_o = 0;
int_i = 0;
d_o_filt = 0;
err_o_prev = 0;


r_traj = z0*ones(N,1);
r_traj(round(5/Ts):end) = 40; % Determination of wanted trajectory

uMin = 0;
uMax = 10;

vfanMin = 0;
vfanMax = 10;

%% control loop

openinout;

tic;
for k = 1:N

    [in1,in2,in3,in4,in5,in6,in7,in8] = anain;

    vfan_mes = in1;
    z_mes = tension_to_cm(in2);
    
    % Outer Loop Control

    err_o = r_traj(k) - z_mes;

    d_o_filt = (d_o_filt + N_o*Ts*Kd_o*(err_o-err_o_prev)/Ts)/(1+N_o*Ts); % filtered derivative action (discrete form)
    % very smart thanks chat gpt

    vfan_corr = Kp_o*err_o + int_o + d_o_filt;

    vfan_ref = min(max(vfan_0+vfan_corr,vfanMin),vfanMax); % bounds vfan_0+vfan_corr, witch is operating point plus correction
    Datavfanref(k) = vfan_ref;
    
    if (vfan_ref == vfan_0+vfan_corr) || (err_o*(vfan_ref-(vfan_0+vfan_corr)) < 0) % anti windup in case of motor saturation
        int_o = int_o + Ki_o*Ts*err_o; % integral action on outer loop
    end

    err_o_prev = err_o;

    % Inner Loop Control

    err_i = vfan_ref-vfan_mes; %compare needed fan velocity with actual.

    u_corr = Kp_i*err_i + int_i; %calculation of correction 

    u_cmd = min(max(u0+u_corr,uMin),uMax); % bounds u0+u_corr, witch is operating point plus correction

    if (u_cmd == u0+u_corr) || (err_i*(u_cmd-(u0+u_corr)) < 0) % anti windup in case of command saturation
        int_i = int_i + Ki_i*Ts*err_i; % integral action on inner loop
    end

    anaout(u_cmd,0);

    Data(k,1) = vfan_mes;
    Data(k,2) = z_mes;
    DataCommands(k,1) = u_cmd;

    while toc < k*Ts % to prevent matlab to go "too fast"
    end

end


anaout(0,0);
closeinout;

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
plot(time,Datavfanref,'r--','LineWidth',1.2);
ylabel('Fan velocity (V)');
legend('Measured','Reference');
grid on;

subplot(3,1,3);
plot(time,DataCommands);
ylabel('Motor command (V)');
xlabel('Time (s)');
grid on;

