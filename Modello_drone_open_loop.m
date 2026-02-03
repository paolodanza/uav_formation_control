clc, close all, clear all

% Parameters
dt = 0.1; % sample time
g = 9.81; % gravity acceleration
m = 1.38; % mass of the drone
Jxx = 0.0037;
Jyy = 0.0037;
Jzz = 0.0073; %% Inertia components

% Drone : State space representation
A = [eye(6) [eye(3)*dt;zeros(3)] [zeros(3);0 0 dt;0 dt 0;dt 0 0];
    zeros(6,4) [-dt*g 0 0 0 0 0]' [0 -dt*g 0 0 0 0]' eye(6)];
B = [zeros(8,4); 
    -dt/m 0 0 0;
    0 dt/Jxx 0 0;
    0 0 dt/Jyy 0;
    0 0 0 dt/Jzz];
C = eye(12);
D = 0;
sys = ss(A,B,C,D,dt);


x0 = [0 0 0 0 0 0 0 0 0 0 0 0]; % Initial conditions
t = 0:dt:50; % Time vector

% Input definition
a = 0.8;
w2dot = 2.0944;
u1 = [-m*a*ones(25,1); m*a*ones(25,1); 0*ones(length(t)-50,1)];
u2 = 0*ones(length(t),1);
u3 = [Jyy*w2dot*ones(5,1); -Jyy*w2dot*ones(5,1); -Jyy*w2dot*ones(5,1); Jyy*w2dot*ones(5,1); 
      -Jyy*w2dot*ones(5,1); Jyy*w2dot*ones(5,1); Jyy*w2dot*ones(5,1); -Jyy*w2dot*ones(5,1);
      0*ones(length(t)-40,1)];
u4 = 0*ones(length(t),1);
U = [u1 u2 u3 u4];

% Plot
[y,T,x] = lsim(sys,U,t,x0);

figure(1)
subplot(3,2,1)
plot(t,x(:,1)), title('x')
subplot(3,2,3)
plot(t,x(:,2)), title('y')
subplot(3,2,5)
plot(t,x(:,3)), title('z')

subplot(3,2,2)
plot(t,x(:,7)), title('xdot')
subplot(3,2,4)
plot(t,x(:,8)), title('ydot')
subplot(3,2,6)
plot(t,x(:,9)), title('zdot')

figure(2)
plot3(x(:,1),x(:,2),x(:,3))
xlabel('X'); ylabel('Y'); zlabel('Z'); 
xlim([-10 10])
ylim([-10 10])
zlim([-10 10])