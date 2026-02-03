clc, clear all, close all

max_iterazioni = 100;
x= [-5 0 0]; % Initial position
x_goal = [10 0 0]; % Target position
step_size = 0.3; % Step size
safety_distance = 2; % Safety distance
epsilon = 0.1; % Stop condition (objective func = 0.01)
obstacles = [0 0 0; 3 0 0; 6 0 0];

figure;xlabel('x'),ylabel('y'),zlabel('z'),grid on

% Obstacles plot
for k = 1: size(obstacles,1)
[X,Y,Z] = sphere;
r = safety_distance;
X2 = X * r;
Y2 = Y * r;
Z2 = Z * r;
surf(X2+obstacles(k,1),Y2+obstacles(k,2),Z2+obstacles(k,3)), hold on,shading interp,colormap turbo,alpha(0.5)  % trasparenza
scatter3(obstacles(k,1),obstacles(k,2),obstacles(k,3),50,'red','filled'),hold on
end
% Target plot
scatter3(x_goal(1),x_goal(2),x_goal(3),100,'red','filled'),hold on

t=1;
while(t<max_iterazioni)
    [gbest,fbest] = PSO_NoConstraint(x,x_goal,obstacles,safety_distance,-step_size,step_size,0,0);
    x=x+gbest;
    scatter3(x(1),x(2),x(3),'blue','filled'),hold on,axis([-10 -10 -10;10 10 10])
    pause(0.1)
    t=t+1;
    if(fbest<epsilon)
        break;
    end    
end
