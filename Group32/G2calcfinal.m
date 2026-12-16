


k    = time >= 8.5;
t    = time(k) - 8.5;
w    = Data(k,1);
z    = position_cm(k);
pre  = t < 0.5;                    % before the pulse
post = t > t(end) - 0.5;           % end of record

du = w - mean(w(pre));
x  = z - mean(z(pre));
dz = mean(x(post));
A  = trapz(t, du);

K   = dz/A ;                                         % [cm/s per V]
tau = t(end) - trapz(t,x)/dz - trapz(t,t.*du)/A  ;   % [s]

% check the model against the measurement
s = tf('s');
G = K/(s*(tau*s+1));
disp('===== IDENTIFIED G2 =====');
G

figure;
subplot(2,1,1); plot(t,du); grid on; ylabel('\Delta fan velocity [V]');
subplot(2,1,2); plot(t,x,'b',t,lsim(G,du,t),'r--'); grid on;
ylabel('\Delta position [cm]'); xlabel('Time [s]'); legend('Measured','Model');