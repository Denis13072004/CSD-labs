% % G2trial

u = Data(:,2);
y=Data(:,1).';%in1 = ball position
u = u-mean(u(1:100));
offset=mean(y(1:100));
%Operating point
SystemOrder=[0 1]; %Number of zeros and of poles (0 and 2), respectively.
sysIdent=IdentifySystemgroup32(u,y-offset,SystemOrder,Ts);
figure;
plot(time,y-offset,'.');
hold on;
lsim(sysIdent,u,time);
figure;
plot(sysIdent);                       