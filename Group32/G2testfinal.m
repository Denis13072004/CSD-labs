
openinout;

Ts = 0.01;
lengthExp = 10;
N0 = lengthExp/Ts;

Data = zeros(N0,2);
DataCommands = ones(N0,1);

cond = 1;
i = 1;

tic
time = (0:N0-1)'*Ts;

% Sensor calibration
dist_cm = [18.0, 21.8, 24.0, 34.4, 40.5, 46.0, 50.8, ...
           54.5, 57.5, 60.8, 67.0, 74.2, 80.0, 100.0];

volt_v = [7.47, 7.00, 6.75, 6.67, 6.40, 6.00, 5.38, ...
          4.90, 4.45, 3.95, 3.32, 2.90, 2.70, 2.42];

[volt_sorted,idx] = sort(volt_v);
dist_sorted = dist_cm(idx);

tension_to_cm = @(v) interp1(volt_sorted,dist_sorted,v,'pchip','extrap');

% Experiment
while cond == 1

    if Ts*i < 5
        input = 6.15;
    else
        input = 4.5;
    end

    anaout(input,0);

    [in1,in2,in3,in4,in5,in6,in7,in8] = anain;

    Data(i,1) = in1;
    Data(i,2) = in2;
    DataCommands(i,1) = input;

    if i == N0
        cond = 0;
    end

    while toc <= i*Ts
    end

    i = i+1;
end

closeinout;

%% CONVERT SENSOR VOLTAGE TO POSITION

position_cm = tension_to_cm(Data(:,2));

%% IDENTIFIED TRANSFER FUNCTION

s = tf('s');

K = -23.83;
tau = 0.2464;

G = K/(s*(tau*s+1));

%% REMOVE INITIAL OPERATING POINT

pre = time < 4.5;

u0 = mean(Data(pre,1));
y0 = mean(position_cm(pre));

du = Data(:,1)-u0;
dy = position_cm-y0;

%% SIMULATE MODEL

y_model = lsim(G,du,time);

%% PLOT EXPERIMENTAL VS THEORETICAL

figure;

plot(time,dy,'b','LineWidth',1.5);
hold on;
plot(time,y_model,'r--','LineWidth',1.5);

grid on;
xlabel('Time [s]');
ylabel('Ball position variation [cm]');
title('Experimental vs Theoretical Response');

legend('Experimental response','Theoretical response');
