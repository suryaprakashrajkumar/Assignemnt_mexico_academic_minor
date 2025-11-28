clear; close all;
r=0.04445; %Qbot wheels radius 
d=0.393;  %Qbot wheels-axis length

M=[[r/2 r/2];[r/d -r/d]]; %Transformation Matrix
Minv=inv(M); % Inverse Transformation Matrix


%Sampling Time
Ts=0.15;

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


%Index for scanning the trajectory
K=1;
Kf=length(xr);


%% CONTROL PARAMETERS
%State Variables
n=3;
%Input Variables
m=2;

v0=vr(1);
v=v0;


%% Input Constraints
wrmax=10; %Right wheel limits
wlmax=wrmax; %Left wheel limits
 


%% Variables to store and plot the results
tt=[];
useq=[];
qseq=q0;
wrwlseq=[];


vwseq=[];
enrg_seq=[];

%% TRACKING CONTROL SIMULATION
for i=0:Ts:10000000
    
    tt=[tt i];
    
    %Store state sequence
    x=qseq(1,end);
    y=qseq(2,end);
    theta=qseq(3,end);
    
    %Computing the control law 
    [v,w]=Trajectory_Tracking_law(x,y,theta,xr(K),yr(K),xdr(K),ydr(K),xddr(K),yddr(K),v,Ts,kp1,kp2,kd1,kd2) %this is just sample varibles you need 
    
    %Computing the SATURATION on the linear and angular velocities starting from right
    %and left wheels angular velocities limits 
    [v,w]=unicycle_saturation(wrmax,wlmax,v,w,r,d);
    
    vw=[v;w];
 
    %Feeding the control inputs v(k) and w(k) into the differential drive
    %model, using ode45 (Runge-Kutta solver)
    v1=vw(1); w1=vw(2);
    t=0:0.00001:Ts;
    [t,q]= ode45(@(t,q,v,w)DiffDrive(t,q,v1,w1),t,qseq(:,end));
  
     %Updating the state sequence
    qseq=[qseq q(end,:)'];
    
    if K==Kf %If the trajetcory index reaches Kf the simulation is over
        break;
    end
    
    
    K=K+1; %Updating trajectory index
    
end




%%put your plots here




