clear;clc;close all
%  This project presents an LP-based approach for optimal PID controller tuning.
%  The optimization algorithm and simulations were implemented using MATLAB
%  to evaluate controller performance and system response.

%  I selected the following paper and tried to simulate its method as a simple exercise during my studies:
%  Oliveira, E. J., et al. (2014). Linear Programming for Optimum PID Controller Tuning. Applied Mathematics, 5, 886–897.
%  https://doi.org/10.4236/am.2014.56084
%% Defination
%Step input
t=0:0.01:7;
u=ones(size(t)); 
%system Transform Function
s=tf([1 0],1); 
sys_G=50/(s*(s+1)*(s+5));
%desired system Transform Function
omega=3;zeta=1;
sys_C=omega^2/(s*s+2*zeta*s+omega*omega);

%% Determine Signals According to the Desired System
C=lsim(sys_C,u,t);
E=1-C;
PID_in=lsim(sys_G,E,t);
D_v=lsim(s/(0.001*s+1),PID_in,t);

%% Creat LP matrix A,b,c,xmin and xmax
b=(C(2:end)-C(1:end-1));
a1=(D_v(2:end)-D_v(1:end-1));
a2=PID_in(2:end);
a3=PID_in(1:end-1);
a4=eye(length(a3));
a5=-eye(length(a3));
A=[a1 a2 a3 a4 a5];
c=[0,0,0,ones(1,2*length(a3))];
xmin=[0 0 -100 zeros(1,2*length(a3))]';
xmax=[50 100 10 200*ones(1,2*length(a3))]';

%% solve LP problem
[x,fval,exitflag,output,lambda] = linprog(c,[],[],A,b,xmin,xmax);

%% Extract PID Constant acording paper
Kp=(x(2)-x(3))/2;
Ki=(x(2)+x(3))/0.01;
Kd=x(1);
clearvars -except Ki Kd Kp sys_C sys_G t u s
%% test and plot Answer
figure
lsim(sys_C,u,t) % Exact output of desired system
hold on
PID_Controler=(Ki/s)+Kp+(Kd*s/(0.001*s+1));
TF_C=feedback(PID_Controler*sys_G,1);
lsim(TF_C,u,t,'--r')% output with designed PID controller