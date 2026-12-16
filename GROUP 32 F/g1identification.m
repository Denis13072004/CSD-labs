
clearvars -except Ts Data DataCommands time

openinout;

%% variable definitions

Ts = 0.01;
lengthExp = 8;
N0 = round(lengthExp/Ts);
Data = zeros(N0,1);
DataCommands = zeros(N0,1);
i = 1;
cond = 1;
time = (0:N0-1)'*Ts;

steptime = 4;

tic;

%% experiment
while cond == 1
    
    if i*Ts < steptime
        input = 4.5;
    else
        input = 5.5; % we choose these values because they are around our known operating point
    end

    anaout(input,0);

    [in1,in2,in3,in4,in5,in6,in7,in8] = anain;

    Data(i,1) = in1; 
    DataCommands(i,1) = input;


    while toc < i*Ts
    end
    if i == N0
        cond = 0;
    end

    i = i+1;
end

closeinout;

%% experimental plots

figure;

subplot(2,1,1);
plot(time,DataCommands,'LineWidth',1.5);
ylabel('Motor command (V)');
grid on;

subplot(2,1,2);
plot(time,Data(:,1),'LineWidth',1.5);
xlabel('Time (s)');
ylabel('Fan velocity');
grid on;


%% experimental data

u = DataCommands(:);
vfan = Data(:,1);
vfan = vfan(:);

t = time(:);
ident_baseline=(t>=1.5) & (t < 3);

u0 = mean(u(ident_baseline)); %calculate mean values before step
vfan0 = mean(vfan(ident_baseline));

u_ident = u-u0;
vfan_ident = vfan-vfan0; %remove operating points

%% Theorethical G1

s = tf('s');
G1 = 1.2/(0.15*s+1);
disp('theroetical G1'); %previously identified G1
G1

y0 = mean(vfan_ident(ident_baseline));
vfan_sim = lsim(G1,u_ident,t)+y0;

%% Comparaison plots

figure;

plot(t,vfan_ident,'k','LineWidth',1.8);
hold on;

plot(t,vfan_sim,'r--','LineWidth',1.8);

grid on;

xlabel('Time (s)');
ylabel('Motor velocity');

legend('Experimental velocity','Theoretical model');

title('Validation of motor transfer function G1');

%% G1 Matlab Calculation

data_exp = iddata(vfan_ident, u_ident, Ts);
G1_clc = tfest(data_exp, 1, 0);

disp("G1 matlab");
G1_clc

figure(3)
clf;
plot(t,vfan_ident);hold on;
plot(t,vfan_sim);
grid on;
xlabel('Time [s])');
ylabel('Motor velocity [V]');
legend('experimental velocity');
title('Validation of motor transfer function');



