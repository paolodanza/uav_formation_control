clc, clear all, close all
%% Parameters
dt = 0.01; % sample time
g = 9.81; % gravity acceleration
m = 1.38; % mass of the drone
Jxx = 0.0037;
Jyy = 0.0037;
Jzz = 0.0073; %% Inertia components
t_discrete = 0:dt:100*dt; % Time vector

%% Drones (objects)
x01 = [0 0 0 0 0 0 0 0 0 0 0 0]; % Initial conditions 
x02 = [0 1 0 0 0 0 0 0 0 0 0 0]; % Initial conditions 
x03 = [0 2 0 0 0 0 0 0 0 0 0 0]; % Initial conditions
% x01 = [0 0 0 0 0 0 0 0 0 0 0 0]; % Initial conditions per partenza a triangolo
% x02 = [0 1 0 0 0 0 0 0 0 0 0 0]; % Initial conditions per partenza a triangolo
% x03 = [0 0.5 sqrt(3)/2 0 0 0 0 0 0 0 0 0]; % Initial conditions per partenza a triangolo
drone1 = drone(dt,m,Jxx,Jyy,Jzz,x01);
drone2 = drone(dt,m,Jxx,Jyy,Jzz,x02);
drone3 = drone(dt,m,Jxx,Jyy,Jzz,x03);

%% Path planning (offline)
x_uav1 = drone1.initial_position(1:3);
x_uav2 = drone2.initial_position(1:3);
x_uav3 = drone3.initial_position(1:3);
% Parametri: 
x_target = [15 0 3];        % [x_target y_target z_target]

% obstacles = [make_tower(4,-2,10);
%              make_tower(4,-3,10);
%              make_tower(4,-4,10);
%              make_tower(4,-5,10);
%              make_tower(6,5,2);
%              make_tower(6,6,2);
%              make_tower(7,5,3);
%              make_tower(7,6,3);
%              make_tower(8,7,4);
%              make_tower(7,-1,7);
%              make_tower(7,-2,8);
%              make_tower(7,-3,9);
%              make_tower(8,0,8);
%              make_tower(8,-1,9);
%              make_tower(8,-2,10);
%              make_tower(11,-3,5);
%              make_tower(11,-4,5);
%              make_tower(12,-3,4);
%              make_tower(12,-4,4);
%              make_tower(13,-7,8);
%              make_tower(14,5,10);
%              make_tower(14,6,10);
%              make_tower(13,8,7);
%              make_tower(11,4,8)
%              3, 3, 1;
%              8, -7, 3;
%              9, 3, 2];

obstacles = [3 4 3; 8 0 3;12 0 8];  % [x_obs1 y_obs1 y_obs1; 2 ; ...]
step_size = 0.2;             % [m] Step size per ogni coordinata
safety_distance = 1;        % minima distanza in modulo da ogni ostacolo
iter = 0; max_iterations = 1000;     % numero di PSO da fare (!!! Deve tenere conto del step_size)
epsilon = 1;                % soglia arresto
L = 1;                      % modulo della distanza reciproca tra i droni

sensor_range = 2 ; % [m] range di distanza rilevata dal sensore
Ts_fleet_control = sensor_range/step_size; % periodo di campionamento del controllo di alto livello

% Opzioni PSO
    options = optimoptions('particleswarm', ...
        'SwarmSize', 50, ...
        'MaxIterations', 200, ...
        'Display', 'off');


trajectory1 = x_uav1; % inizializza traiettoria
trajectory2 = x_uav2; 
trajectory3 = x_uav3; 

trajectory1_full = x_uav1; % inizializza traiettoria teorica completa
trajectory2_full = x_uav2; 
trajectory3_full = x_uav3; 

real_traj1 = x_uav1; % inizializza traiettoria reale completa 
real_traj2 = x_uav2;
real_traj3 = x_uav3;

% figure(2), grid on, xlim([0 10]), axis equal, hold on, view(3)
tic
while ((norm(x_uav1 - x_target) > epsilon) || ...
         (norm(x_uav2 - x_target) > epsilon) || ...
         (norm(x_uav3 - x_target) > epsilon))   
            % && iter < max_iterations    % se uno dei 3 droni arriva vicino di un epsilon o si sono fatte max iterations, si stoppa

%while(iter < max_iterations)
        iter = iter + 1;
        
        % PSO UAV1
        direction1 = particleswarm(@(dir) path_cost(x_uav1 + dir, x_target, obstacles, safety_distance,L,[x_uav2;x_uav3]), ...
            3, -step_size * ones(1,3), step_size * ones(1,3), options);
       

        % PSO UAV2
        direction2 = particleswarm(@(dir) path_cost(x_uav2 + dir, x_target, obstacles, safety_distance,L,[x_uav1;x_uav3]), ...
            3, -step_size * ones(1,3), step_size * ones(1,3), options);


        % PSO UAV3
        direction3 = particleswarm(@(dir) path_cost(x_uav3 + dir, x_target, obstacles, safety_distance,L,[x_uav1;x_uav2]), ...
            3, -step_size * ones(1,3), step_size * ones(1,3), options);
       
        x_uav1 = x_uav1 + direction1;
        trajectory1(end+1, :) = x_uav1;       
        x_uav2 = x_uav2 + direction2;
        trajectory2(end+1, :) = x_uav2;      
        x_uav3 = x_uav3 + direction3;
        trajectory3(end+1, :) = x_uav3;

        trajectory1_full(end+1, :) = x_uav1;
        trajectory2_full(end+1, :) = x_uav2;
        trajectory3_full(end+1, :) = x_uav3;

        if(mod(iter,Ts_fleet_control)==0)
        % if(iter~=Ts_fleet_control)
        %     for point=5:-1:1
        %         increment = 2;
        %         if(norm(trajectory1(point,:)-x_target)>norm(real_traj1(end,:)-x_target))
        %             trajectory1(point,:)=[trajectory1(point,1)+increment trajectory1(point,2)+increment trajectory1(point,3)+increment];
        %         end
        %         if(norm(trajectory2(point,:)-x_target)>norm(real_traj2(end,:)-x_target))
        %             trajectory2(point,:)=[trajectory2(point,1)+increment trajectory2(point,2)+increment trajectory2(point,3)+increment];
        %         end            
        %         if(norm(trajectory3(point,:)-x_target)>norm(real_traj3(end,:)-x_target))
        %             trajectory3(point,:)=[trajectory3(point,1)+increment trajectory3(point,2)+increment trajectory3(point,3)+increment];
        %         end     
        %     end
        % end

            state_ref1 = [trajectory1 0*ones(Ts_fleet_control+1,9)]; % State input reference drone 1
            state_ref2 = [trajectory2 0*ones(Ts_fleet_control+1,9)]; % State input reference drone 2
            state_ref3 = [trajectory3 0*ones(Ts_fleet_control+1,9)]; % State input reference drone 3 
            
            t_discrete_act = 0:dt:(Ts_fleet_control)*dt;

            drone1 = drone1.follow_trajectory(dt,t_discrete_act,state_ref1);
            drone2 = drone2.follow_trajectory(dt,t_discrete_act,state_ref2);
            drone3 = drone3.follow_trajectory(dt,t_discrete_act,state_ref3);

            real_traj1 = [real_traj1; drone1.getX drone1.getY drone1.getZ];
            real_traj2 = [real_traj2; drone2.getX drone2.getY drone2.getZ];
            real_traj3 = [real_traj3; drone3.getX drone3.getY drone3.getZ];

            x_uav1 = real_traj1(end,:); % scambio di informazioni dei droni sulla posizione attuale
            x_uav2 = real_traj2(end,:);
            x_uav3 = real_traj3(end,:);   

            trajectory1 = x_uav1; % re-inizializzo traiettoria attuale
            trajectory2 = x_uav2;
            trajectory3 = x_uav3;

            drone1.initial_position = drone1.trajectory(end,:);
            drone2.initial_position = drone2.trajectory(end,:);
            drone3.initial_position = drone3.trajectory(end,:);  
            
            % %plot traiettorie intermedie droni 
            % plot3(drone1.getX, drone1.getY, drone1.getZ,'r');
            % plot3(drone2.getX, drone2.getY, drone2.getZ,'b');
            % plot3(drone3.getX, drone3.getY, drone3.getZ,'g');
            % pause(0.1);
        end
end
for time=1:(Ts_fleet_control-length(trajectory1(:,1)))
    trajectory1 = [trajectory1;trajectory1(end,:)];
    trajectory2 = [trajectory2;trajectory2(end,:)];
    trajectory3 = [trajectory3;trajectory3(end,:)];
end
            state_ref1 = [trajectory1 0*ones(Ts_fleet_control,9)]; % State input reference drone 1
            state_ref2 = [trajectory2 0*ones(Ts_fleet_control,9)]; % State input reference drone 2
            state_ref3 = [trajectory3 0*ones(Ts_fleet_control,9)]; % State input reference drone 3 
            
            t_discrete_act = 0:dt:(Ts_fleet_control-1)*dt;

            drone1 = drone1.follow_trajectory(dt,t_discrete_act,state_ref1);
            drone2 = drone2.follow_trajectory(dt,t_discrete_act,state_ref2);
            drone3 = drone3.follow_trajectory(dt,t_discrete_act,state_ref3);

            real_traj1 = [real_traj1; drone1.getX drone1.getY drone1.getZ];
            real_traj2 = [real_traj2; drone2.getX drone2.getY drone2.getZ];
            real_traj3 = [real_traj3; drone3.getX drone3.getY drone3.getZ];
toc
%% Plot traiettorie calcolate
% Risultato finale
% figure(3); 
% subplot(2,1,1),hold on; grid on;
% plot3(trajectory1_full(:,1), trajectory1_full(:,2), trajectory1_full(:,3), 'r-', 'LineWidth', 2);
% 
% plot3(trajectory2_full(:,1), trajectory2_full(:,2), trajectory2_full(:,3), 'g-', 'LineWidth', 2);
% 
% plot3(trajectory3_full(:,1), trajectory3_full(:,2), trajectory3_full(:,3), 'y-', 'LineWidth', 2);
% scatter3(x_target(1),x_target(2),x_target(3),50)
%% PLOT SIMULAZIONE TRAIETTORIE CALCOLATE

% Calcola la lunghezza massima tra le tre traiettorie
% max_len = max([size(trajectory1,1), size(trajectory2,1), size(trajectory3,1)]);
% 
% % Per ogni tempo t
% for t = 1:max_len
%     cla;  % Pulisce la figura ogni frame
% 
%     % Disegna traiettorie fino a quel punto
%     if t <= size(trajectory1,1)
%         plot3(trajectory1(1:t,1), trajectory1(1:t,2), trajectory1(1:t,3), 'r-', 'LineWidth', 1.5);
%         scatter3(trajectory1(t,1), trajectory1(t,2), trajectory1(t,3), 80, 'r', 'filled');
%     else
%         plot3(trajectory1(:,1), trajectory1(:,2), trajectory1(:,3), 'r-', 'LineWidth', 1.5);
%         scatter3(trajectory1(end,1), trajectory1(end,2), trajectory1(end,3), 80, 'r', 'filled');
%     end
% 
%     if t <= size(trajectory2,1)
%         plot3(trajectory2(1:t,1), trajectory2(1:t,2), trajectory2(1:t,3), 'g-', 'LineWidth', 1.5);
%         scatter3(trajectory2(t,1), trajectory2(t,2), trajectory2(t,3), 80, 'g', 'filled');
%     else
%         plot3(trajectory2(:,1), trajectory2(:,2), trajectory2(:,3), 'g-', 'LineWidth', 1.5);
%         scatter3(trajectory2(end,1), trajectory2(end,2), trajectory2(end,3), 80, 'g', 'filled');
%     end
% 
%     if t <= size(trajectory3,1)
%         plot3(trajectory3(1:t,1), trajectory3(1:t,2), trajectory3(1:t,3), 'y-', 'LineWidth', 1.5);
%         scatter3(trajectory3(t,1), trajectory3(t,2), trajectory3(t,3), 80, 'y', 'filled');
%     else
%         plot3(trajectory3(:,1), trajectory3(:,2), trajectory3(:,3), 'y-', 'LineWidth', 1.5);
%         scatter3(trajectory3(end,1), trajectory3(end,2), trajectory3(end,3), 80, 'y', 'filled');
%     end
% 
%     pause(0.1);
% end
% 
% plot3(x_target(1), x_target(2), x_target(3), 'bo', 'MarkerSize', 10, 'MarkerFaceColor', 'b');
% for i = 1:size(obstacles, 1)
%     scatter3(obstacles(i,1), obstacles(i,2), obstacles(i,3), 100, 'k', 'filled');
% end
% 
% scatter3(trajectory1(end,1), trajectory1(end,2), trajectory1(end,3), 100, 'r', 'filled');
% scatter3(trajectory2(end,1), trajectory2(end,2), trajectory2(end,3), 100, 'r', 'filled');
% scatter3(trajectory3(end,1), trajectory3(end,2), trajectory3(end,3), 100, 'r', 'filled');
% 

% xlabel('X'); ylabel('Y'); zlabel('Z');
% title('Percorso UAV con ostacoli');
% view(3)
% axis equal;
% legend('UAV1','UAV2','UAV3')

displacements = [];
for i=1:size(trajectory1(:,1))
    displacements = [displacements; norm(trajectory1(i,:)-trajectory2(i,:)) norm(trajectory2(i,:)-trajectory3(i,:)) norm(trajectory1(i,:)-trajectory3(i,:))];
end

%% Trajectory tracking droni
% state_ref1 = [trajectory1 0*ones(length(t_discrete),9)]; % State input reference drone 1
% state_ref2 = [trajectory2 0*ones(length(t_discrete),9)]; % State input reference drone 2
% state_ref3 = [trajectory3 0*ones(length(t_discrete),9)]; % State input reference drone 3
% 
% drone1 = drone1.follow_trajectory(dt,t_discrete,state_ref1);
% drone2 = drone2.follow_trajectory(dt,t_discrete,state_ref2);
% drone3 = drone3.follow_trajectory(dt,t_discrete,state_ref3);

displacements_real = [];
distance_obs_real = [];
for h=1:size(real_traj1(:,1))
    displacements_real = [displacements_real; norm(real_traj1(h,1:3)-real_traj2(h,1:3)), ...
                                norm(real_traj2(h,1:3)-real_traj3(h,1:3)), ...
                                 norm(real_traj1(h,1:3)-real_traj3(h,1:3))];

    distance_obs_real = [distance_obs_real; norm(real_traj1(h,1:3)-obstacles), ...
                                norm(real_traj2(h,1:3)-obstacles), ...
                                 norm(real_traj1(h,1:3)-obstacles)];    

end

% plot ultima traiettoria dei droni
% subplot(2,1,2),hold on; grid on;
% plot3(drone1.getX,drone1.getY,drone1.getZ)
% plot3(drone2.getX,drone2.getY,drone2.getZ)
% plot3(drone3.getX,drone3.getY,drone3.getZ)
% scatter3(x_target(1),x_target(2),x_target(3),50)
% view(3)
% legend('UAV1','UAV2','UAV3')
% xlabel('x'),ylabel('y'),zlabel('z')

% Plot traiettorie complete droni 
figure(1)

% Subplot superiore (3D)
ax1 = subplot(2,1,1); 
grid on, hold on, xlim([0 15]), axis equal
view(3)
title("Drones trajectories")
xlabel('x'), ylabel('y'), zlabel('z')

% Drone trajectories
plot3(real_traj1(:,1), real_traj1(:,2), real_traj1(:,3), 'Color', [1 0 1], 'LineWidth', 2)  % Magenta
plot3(real_traj2(:,1), real_traj2(:,2), real_traj2(:,3), 'b', 'LineWidth', 2)              % Blu
plot3(real_traj3(:,1), real_traj3(:,2), real_traj3(:,3), 'g', 'LineWidth', 2)              % Verde

% Ostacoli e target
scatter3(obstacles(:,1), obstacles(:,2), obstacles(:,3), 50, 'filled', 'red')
% for k=1:size(obstacles(:,1))
%     scatter3(obstacles(k,1),obstacles(k,2),obstacles(k,3),50,'filled','red')
%     % text(obstacles(k,1), obstacles(k,2), obstacles(k,3)+0.5, 'Obstacle', 'Color', 'Red', 'FontWeight', 'bold')    
% end
scatter3(x_target(1), x_target(2), x_target(3), 50, 'filled', 'cyan')
% text(x_target(1), x_target(2), x_target(3)+0.5, 'Target', 'Color', 'cyan', 'FontWeight', 'bold')

% Legenda orizzontale sopra il grafico
lgd = legend('Drone 1','Drone 2','Drone 3','Obstacles','Target');
set(lgd, 'Orientation', 'horizontal', 'Location', 'northoutside', 'Box', 'off')

% Allargamento asse per evitare che la legenda spinga il grafico
pos = get(ax1, 'Position');
pos(3) = 0.85;  % Aumenta la larghezza
set(ax1, 'Position', pos)

% Subplot x
subplot(2,3,4), grid on, hold on
title("x"), xlabel("Iterations"), ylabel("x [m]"), ylim([0 20])
plot(1:h, real_traj1(:,1), 'Color', [1 0 1]);  % Magenta
plot(1:h, real_traj2(:,1), 'b'); 
plot(1:h, real_traj3(:,1), 'g');
scatter(h, x_target(1), 50, 'filled', 'cyan');
% text(h, x_target(1)+1, 'Target', 'Color', 'cyan', 'FontWeight', 'bold');
legend('Drone 1','Drone 2','Drone 3','Target', 'Location', 'north')

% Subplot y
subplot(2,3,5), grid on, hold on
title("y"), xlabel("Iterations"), ylabel("y [m]"), ylim([0 20])
plot(1:h, real_traj1(:,2), 'Color', [1 0 1]);  % Magenta
plot(1:h, real_traj2(:,2), 'b'); 
plot(1:h, real_traj3(:,2), 'g');
scatter(h, x_target(2), 50, 'filled', 'cyan');
% text(h, x_target(2)+1, 'Target', 'Color', 'cyan', 'FontWeight', 'bold');
legend('Drone 1','Drone 2','Drone 3','Target', 'Location', 'north')

% Subplot z
subplot(2,3,6), grid on, hold on
title("z"), xlabel("Iterations"), ylabel("z [m]"), ylim([0 20])
plot(1:h, real_traj1(:,3), 'Color', [1 0 1]);  % Magenta
plot(1:h, real_traj2(:,3), 'b'); 
plot(1:h, real_traj3(:,3), 'g');
scatter(h, x_target(3), 50, 'filled', 'cyan');
legend('Drone 1','Drone 2','Drone 3','Target', 'Location', 'north')
% text(h, x_target(3)+1, 'Target', 'Color', 'cyan',_





% Plot displacements
figure(2), grid on, hold on
plot(1:h, displacements_real(:,1)), 
plot(1:h, displacements_real(:,2)),
plot(1:h, displacements_real(:,3)),

% Linea di riferimento: viola scuro, tratteggiata, ben visibile
yline(1, '--', 'Color', [1 0 1], 'LineWidth', 2);

legend('1-2','2-3','1-3','Reference')
title('Relative Displacements'), xlabel('Iterations'), ylabel('Distances [m]')
xlim([0 h]), ylim([0 2])




%% Simulation
% figure(3),hold on, grid on, view(3)
% xlabel('x'), ylabel('y'), zlabel('z')
% xlim([0 20]),ylim([-2 5]),zlim([-2 4])
% for i=1:h
% cla
% scatter3(real_traj1(i,1),real_traj1(i,2),real_traj1(i,3),50,'filled','red')
% scatter3(real_traj2(i,1),real_traj2(i,2),real_traj2(i,3),50,'filled','blue')
% scatter3(real_traj3(i,1),real_traj3(i,2),real_traj3(i,3),50,'filled','green')
% 
% plot3(real_traj1(1:i,1),real_traj1(1:i,2),real_traj1(1:i,3),'red')
% plot3(real_traj2(1:i,1),real_traj2(1:i,2),real_traj2(1:i,3),'blue')
% plot3(real_traj3(1:i,1),real_traj3(1:i,2),real_traj3(1:i,3),'green')
% 
% scatter3(x_target(1),x_target(2),x_target(3), 50, 'filled', 'cyan');
% text(x_target(1),x_target(2), x_target(3)+0.5, 'Target', 'Color', 'cyan', 'FontWeight', 'bold');
% 
% for k=1:size(obstacles(:,1))
%     scatter3(obstacles(k,1),obstacles(k,2),obstacles(k,3),50,'filled','red')
%     text(obstacles(k,1), obstacles(k,2), obstacles(k,3)+0.5, 'Obstacle', 'Color', 'Red', 'FontWeight', 'bold')    
% end
% 
%  pause(0.0001)
% end
