clc, close all, clear all
% Parameters
dt = 0.1; % sample time
g = 9.81; % gravity acceleration
m = 1.38; % mass of the drone
Jxx = 0.0037;
Jyy = 0.0037;
Jzz = 0.0073; %% Inertia components

% Drone : State space representation
sys = drone_model(dt,m,Jxx,Jyy,Jzz);
x0 = [0 0 0 0 0 0 0 0 0 0 0 0]; % Initial conditions
t_discrete = 0:dt:50; % Time vector

% LQR 
Q = sys.C'*sys.C;
Q(1,1)=100; Q(2,2)=100; Q(3,3)=100;
R = 1;

[K,S,p] = dlqr(sys.A,sys.B,Q,R); % Compute state feedback matrix
Ak = sys.A-sys.B*K;
Bk = sys.B*K;
sys_cl = ss(Ak,Bk,sys.C,0,dt); % Closed loop system

% Compute the desired trajectory x,y,z
 % xref = 5*ones(1,length(t_discrete));
 % yref = -7*ones(1,length(t_discrete));
 % zref = 8*ones(1,length(t_discrete));
xref = 10 * cos(t_discrete);
yref = 10 * sin(t_discrete);
zref = t_discrete;

state_ref = [xref' yref' zref' 0*ones(length(t_discrete),9)]; % State input reference

% Plot
[y,t,x] = lsim(sys_cl,state_ref,t_discrete,x0);

figure(1)
subplot(3,2,1)
plot(t,x(:,1)), title('x'), hold on
plot(t,xref')
subplot(3,2,3)
plot(t,x(:,2)), title('y'), hold on
plot(t,yref')
subplot(3,2,5)
plot(t,x(:,3)), title('z'), hold on
plot(t,zref')

subplot(3,2,2)
plot(t,x(:,7)), title('xdot')
subplot(3,2,4)
plot(t,x(:,8)), title('ydot')
subplot(3,2,6)
plot(t,x(:,9)), title('zdot')

figure(2)
subplot(3,2,1)
plot(t,x(:,4)), title('psi')
subplot(3,2,3)
plot(t,x(:,5)), title('theta')
subplot(3,2,5)
plot(t,x(:,6)), title('phi')

subplot(3,2,2)
plot(t,x(:,10)), title('psi dot')
subplot(3,2,4)
plot(t,x(:,11)), title('theta dot')
subplot(3,2,6)
plot(t,x(:,12)), title('phi dot')

figure(3)
plot3(x(:,1),x(:,2),x(:,3)), hold on
plot3(xref',yref',zref')
xlabel('X'); ylabel('Y'); zlabel('Z'); 
xlim([-10 10])
ylim([-10 10])
zlim([-10 50])