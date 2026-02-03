function cost = path_cost(x, x_target, obstacles, safety_distance,L,UAV_position)

dist_goal = norm(x-x_target);
 Bgoal= 1; B1 = 100; B2 = 100; Bwalls = 1000;
N_obst = size(obstacles,1);
constraint_obs = [];
for j=1:N_obst
    constraint_obs = [constraint_obs; max(safety_distance - norm(x-obstacles(j,:)),0)];
end

dist_obs = B1 * sum(constraint_obs);

constraint_drones = [];
for k=1:2
    constraint_drones = [constraint_drones; max(L-norm(x-UAV_position(k,:)),0)];
    constraint_drones = [constraint_drones; max(norm(x-UAV_position(k,:))-(L+0.1),0)];    
end

dist_drones = B2 * sum(constraint_drones); 

xlimit = [0 20];
ylimit = [-10 10];
zlimit = [0 20];
constraint_walls = [];
constraint_walls = [constraint_walls; max(xlimit(1)-x(1),0); max(x(1)-xlimit(2),0)]; % x constraints
constraint_walls = [constraint_walls; max(ylimit(1)-x(2),0); max(x(2)-ylimit(2),0)]; % y constraints
constraint_walls = [constraint_walls; max(zlimit(1)-x(3),0); max(x(3)-zlimit(2),0)]; % z constraints

dist_walls =  Bwalls * sum(constraint_walls); 


cost = Bgoal*dist_goal + dist_obs + dist_drones + dist_walls; 

%fprintf('Cost : %d %d %d || Total : %d\n', ...
%            Bgoal*dist_goal, dist_obs, dist_drones,cost);

end






%%   VECCHIO     
% Distanza al target
%     dist_to_target = norm(x - x_target);
% 
%     % Penalità ostacoli
%     penalty = 0;
%     for i = 1:size(obstacles, 1)
%         obs_pos = obstacles(i, 1:3);  % [x y z]
% 
%         dist_to_obs = norm(x - obs_pos);
% 
%         if dist_to_obs < safety_distance
%             penalty = penalty + 10000 * (safety_distance - dist_to_obs)^2;
%         end
%     end
% 
%     % Costo totale
%     cost = dist_to_target + penalty;
% end