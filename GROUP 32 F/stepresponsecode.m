
clearvars

openinout; 
Ts=0.01; 
lengthExp=8; 
N0=lengthExp/Ts; 
Data=zeros(N0,2); 
DataCommands=ones(N0,1); 
cond=1; 
i=1; 
tic 
time=0:Ts:(N0-1)*Ts;

while cond==1
    if Ts*i<4
        input=5.5;
    else 
        input =7;
    end
    anaout(input,0);

    [in1,in2,in3,in4,in5,in6,in7,in8]= anain;

    Data(i,1)=in1; 
    Data(i,2)=in2;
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

figure 

plot(time,Data(:,1),time,Data(:,2),time,DataCommands(:));
xlabel = ('Time [s]');
ylabel = ('Motor Command [V]');
