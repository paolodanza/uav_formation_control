clc, close all, clear all
% Parameters
dt = 0.1; % sample time
g = 9.81; % gravity acceleration
m = 1.38; % mass of the drone
Jxx = 0.0037;
Jyy = 0.0037;
Jzz = 0.0073; %% Inertia components
t_discrete = 0:dt:50; % Time vector


x01 = [0 0 0 0 0 0 0 0 0 0 0 0]; % Initial conditions
x02 = [2 0 0 0 0 0 0 0 0 0 0 0]; % Initial conditions
x03 = [1 sqrt(3) 0 0 0 0 0 0 0 0 0 0]; % Initial conditions
drone1 = drone(dt,m,Jxx,Jyy,Jzz,x01);
drone2 = drone(dt,m,Jxx,Jyy,Jzz,x02);
drone3 = drone(dt,m,Jxx,Jyy,Jzz,x03);


% Compute the desired trajectory x,y,z (of the triangle's center) 
 xref = 5*ones(1,length(t_discrete));
 yref = 5*ones(1,length(t_discrete));
 zref = 10*ones(1,length(t_discrete));
 L=3.5;
 theta = (-pi/2)*ones(1,length(t_discrete)); % cambiando questo cambia l'orientamento del triangolo
% xref = 10 * cos(t_discrete);
% yref = 10 * sin(t_discrete);
% zref = t_discrete;
state_ref = [xref' yref' zref' 0*ones(length(t_discrete),9)]; % State input reference

% Compute the desired trajectory x,y,z of Drone 1 2 3
[state_ref1,state_ref2,state_ref3] = drone_trajectory_triangle(state_ref,theta,L);

state_ref1 = path_planning(drone1.initial_position(1:3),[10 0 0],[2 0 0;5 0 0],0.1,length(t_discrete),1);
state_ref2 = path_planning(drone2.initial_position(1:3),[10 0 2],[2 0 0;5 0 0],0.1,length(t_discrete),1);
if(size(state_ref1,1)<length(theta))
    xend = state_ref1(end,1); yend = state_ref1(end,2);zend = state_ref1(end,3);
    for i=size(state_ref1,1)+1:length(theta)
        state_ref1 = [state_ref1; [xend yend zend]];
    end
end

if(size(state_ref2,1)<length(theta))
    xend = state_ref2(end,1); yend = state_ref2(end,2);zend = state_ref2(end,3);
    for i=size(state_ref2,1)+1:length(theta)
        state_ref2 = [state_ref2; [xend yend zend]];
    end
end

state_ref1 = [state_ref1 0*ones(length(theta),9)];
state_ref2 = [state_ref2 0*ones(length(theta),9)];
state_ref3 = [state_ref3 0*ones(length(theta),9)];


% System Response
drone1 = drone1.follow_trajectory(dt,t_discrete,state_ref1);
drone2 = drone2.follow_trajectory(dt,t_discrete,state_ref2);
drone3 = drone3.follow_trajectory(dt,t_discrete,state_ref3);
% [y1,t1,x1] = drone_trajectory_control(dt,t_discrete,drone1.sys,drone1.initial_position,state_ref1);
% [y2,t2,x2] = drone_trajectory_control(dt,t_discrete,drone2.sys,drone1.initial_position,state_ref2);
% [y3,t3,x3] = drone_trajectory_control(dt,t_discrete,drone3.sys,drone1.initial_position,state_ref3);

%Plot

% drone_trajectory_plot(y1,t1,x1,xref,yref,zref);
% drone_trajectory_plot(y2,t2,x2,xref,yref,zref);
% drone_trajectory_plot(y3,t3,x3,xref,yref,zref);

figure(4)
plot3(drone1.getX(),drone1.getY(),drone1.getZ()), hold on

plot3(drone2.getX(),drone2.getY(),drone2.getZ()), hold on

plot3(drone3.getX(),drone3.getY(),drone3.getZ()), hold on
legend('1','2','3')


%plot3(xref',yref',zref')
xlabel('X'); ylabel('Y'); zlabel('Z'),axis equal; 
xlim([-10 10])
ylim([-10 10])
zlim([-10 10])

% figure(5)
% subplot(1,3,1)
% tobsv = 10;
% scatter3(x1(tobsv,1),x1(tobsv,2),x1(tobsv,3),'ob'), hold on
% scatter3(x2(tobsv,1),x2(tobsv,2),x2(tobsv,3),'og'), hold on
% scatter3(x3(tobsv,1),x3(tobsv,2),x3(tobsv,3),'or'), hold on
% 
% scatter3(xref(tobsv),yref(tobsv),zref(tobsv)), hold on
% 
% scatter3(state_ref1(tobsv,1),state_ref1(tobsv,2),state_ref1(tobsv,3),'xb'), hold on
% scatter3(state_ref2(tobsv,1),state_ref2(tobsv,2),state_ref2(tobsv,3),'xg'), hold on
% scatter3(state_ref3(tobsv,1),state_ref3(tobsv,2),state_ref3(tobsv,3),'xr'), hold on
% legend('1','2','3','ref','ref1','ref2','ref3') 
% xlabel('X'); ylabel('Y'); zlabel('Z'); 
% xlim([-10 10])
% ylim([-10 10])
% zlim([-10 10])
% 
% subplot(1,3,2)
% tobsv = 100;
% scatter3(x1(tobsv,1),x1(tobsv,2),x1(tobsv,3),'ob'), hold on
% scatter3(x2(tobsv,1),x2(tobsv,2),x2(tobsv,3),'og'), hold on
% scatter3(x3(tobsv,1),x3(tobsv,2),x3(tobsv,3),'or'), hold on
% 
% scatter3(xref(tobsv),yref(tobsv),zref(tobsv)), hold on
% 
% scatter3(state_ref1(tobsv,1),state_ref1(tobsv,2),state_ref1(tobsv,3),'xb'), hold on
% scatter3(state_ref2(tobsv,1),state_ref2(tobsv,2),state_ref2(tobsv,3),'xg'), hold on
% scatter3(state_ref3(tobsv,1),state_ref3(tobsv,2),state_ref3(tobsv,3),'xr'), hold on
% legend('1','2','3','ref','ref1','ref2','ref3') 
% xlabel('X'); ylabel('Y'); zlabel('Z'); 
% xlim([-10 10])
% ylim([-10 10])
% zlim([-10 10])
% 
% subplot(1,3,3)
% tobsv = 250;
% scatter3(x1(tobsv,1),x1(tobsv,2),x1(tobsv,3),'ob'), hold on
% scatter3(x2(tobsv,1),x2(tobsv,2),x2(tobsv,3),'og'), hold on
% scatter3(x3(tobsv,1),x3(tobsv,2),x3(tobsv,3),'or'), hold on
% 
% scatter3(xref(tobsv),yref(tobsv),zref(tobsv)), hold on
% 
% scatter3(state_ref1(tobsv,1),state_ref1(tobsv,2),state_ref1(tobsv,3),'xb'), hold on
% scatter3(state_ref2(tobsv,1),state_ref2(tobsv,2),state_ref2(tobsv,3),'xg'), hold on
% scatter3(state_ref3(tobsv,1),state_ref3(tobsv,2),state_ref3(tobsv,3),'xr'), hold on
% legend('1','2','3','ref','ref1','ref2','ref3') 
% xlabel('X'); ylabel('Y'); zlabel('Z'); 
% xlim([-10 10])
% ylim([-10 10])
% zlim([-10 10])