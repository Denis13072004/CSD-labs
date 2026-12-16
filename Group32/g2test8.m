%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% G2 - SECOND ORDER TFEST
% MODERATE IDENTIFICATION
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

%% 1. Experimental data

omega = Data(:,1);
position = Data(:,2);

omega = omega(:);
position = position(:);
t = time(:);

Ts = mean(diff(t));

%% 2. Remove initial offsets

N = min(20,length(omega));

omega0 = mean(omega(1:N));
position0 = mean(position(1:N));

omega_id = omega-omega0;
position_id = position-position0;

%% 3. Identification data - complete experiment

data_exp = iddata(position_id,omega_id,Ts);

%% 4. TFEST identification - second order

opt = tfestOptions;
opt.Display = 'on';

G2 = tfest(data_exp,2,0,opt);

disp('===== IDENTIFIED G2 =====');
G2

%% 5. Simulation

position_linear = lsim(G2,omega_id,t-t(1));

%% 6. Output saturation

y_min = 0;
y_max = 5;

position_sim = min(max(position_linear,y_min),y_max);

%% 7. FIT calculation

FIT = 100*(1-norm(position_id-position_sim)/...
    norm(position_id-mean(position_id)));

fprintf('\n===== RESULTS =====\n');
fprintf('FIT = %.2f %%\n',FIT);

%% 8. Comparison

figure;

plot(t,position,'k','LineWidth',1.8);
hold on;

plot(t,position_sim+position0,'r--','LineWidth',1.8);

yline(5,'b:','Saturation limit');

grid on;
xlabel('Time (s)');
ylabel('Ball position');

title(sprintf('G2 Second Order - FIT = %.2f %%',FIT));

legend('Experimental response',...
       'Identified response',...
       'Saturation limit',...
       'Location','best');

%% 9. Zoom on transient

figure;

idx = (t>=9) & (t<=13);

plot(t(idx),position(idx),'k','LineWidth',1.8);
hold on;

plot(t(idx),position_sim(idx)+position0,'r--','LineWidth',1.8);

grid on;
xlabel('Time (s)');
ylabel('Ball position');

title('G2 - Transient comparison (9-13 s)');

legend('Experimental','Identified');

%% 10. Step response

figure;
step(G2);
grid on;
title('Step Response G2');

%% 11. Residuals

figure;

plot(t,position_id-position_sim,'b','LineWidth',1.5);

grid on;
xlabel('Time (s)');
ylabel('Residuals');

title('G2 Residual Analysis');

%% 12. Poles and zeros

disp('Poles of G2:');
disp(pole(G2));

disp('Zeros of G2:');
disp(zero(G2));