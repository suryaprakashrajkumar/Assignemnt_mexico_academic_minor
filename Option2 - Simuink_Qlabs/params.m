close all; clear;
clc;
qlabs_setup

R=0.04445;% radius of wheels [m]       
D= 0.393;% distance between the two wheels [m]

T=[[R/2 R/2];[R/D -R/D]]; %Transformation Matrix
Tinv=inv(T);
Ts= 1/60;       % sampling time [s]
X0=[0 0 0]';% Initial condition of Qbot
% k=0:Ts:2*pi*20;


% t=0; % Constants

eta = 1.5;         % Constant value for eta
alpha = 10;        % Constant value for alpha
 
%% TRAJECTORY PARAMETERS
x0=0; y0=0; theta0=0;
q0=[x0;y0;theta0];  %Initial conditions


%scaling factor of the trajectory
eta=1;
alpha=4;
k=0:Ts:2*pi*alpha*2;

xr=eta*sin(k/alpha); %trajectory position along x axis
yr=eta*sin(k/(2*alpha)); %trajetcory position along y axis


%Velocity trajectory
xdr=eta*cos(k/alpha)*(1/alpha); %trajectory velocity along x axis
ydr=eta*cos(k/(2*alpha))*(1/(2*alpha));%trajectory velocity along y axis

%Acceleration trajectory
xddr=-eta*sin(k/alpha)*(1/alpha)*(1/alpha); %trajetcory acceleration along x axis
yddr=-eta*sin(k/(2*alpha))*(1/(2*alpha))*(1/(2*alpha));%trajetcory acceleration y axis

% Orientation reference
thetar=atan2(ydr,xdr); %Trajectory Orientation

%Adjusting Orientation ( a part of tetha(k) is out of phase
thetar_diff=diff(thetar);
for i=1:length(thetar_diff)
    if thetar_diff(i)<-6
        i1=i+1;
    elseif thetar_diff(i)>6
        i2=i;
    end
end
thetar(i1:i2)=thetar(i1:i2)+2*pi; %Ts=0.15



vr=sqrt(xdr.^2+ydr.^2); %Linear velocity of the trajectory
wr=(yddr.*xdr-xddr.*ydr)./(xdr.^2+ydr.^2); %Angular velocity velocity of the trajectory


%PID parameters should be defined


wrmax=10.0; %Qbot Right wheel limits
wlmax=wrmax; %Qbot Left wheel limits


