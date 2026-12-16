
openinout; 
Ts=0.01; %100Hz
lengthExp=10; 
N0=lengthExp/Ts; 
Data=zeros(N0,2);
DataCommands=ones(N0,1); 
cond=1; 
i=1; 
tic 
time=0:Ts:(N0-1)*Ts; 


while cond==1
    if Ts*i<5
        input=6.15; 
    else          
        input = 4.5;
    end
    anaout(input,0); 
    [in1,in2,in3,in4,in5,in6,in7,in8]=anain;
    Data(i,1) = in1; %in1=motor velocity 
    Data(i,2) = in2; % ball position in volts (seen by infrared sensor)
    DataCommands(i,1) =input ;
    t=toc;
    if t>i*Ts
        disp('Sampling time too small');
    else
        while toc<=i*Ts 
        end
    end
    if i==N0 
        cond=0;
    end
    i=i+1;
end

closeinout 

figure %Open a new window for plot.
xlabel = ('Time [s]');
ylabel = ('Input/Output voltages [V]');
plot(time,Data(:,1),time,Data(:,2),time,DataCommands(:));
