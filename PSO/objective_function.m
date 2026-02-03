function f = objective_function(x,xgoal,obstacles, safety_distance)
% Compute objective function f in x

% Objective function : distance from target
dist_goal = norm(x-xgoal);
B1 = 10000;
N_obst = size(obstacles,1);
constraint_obs = [];
for j=1:N_obst
    constraint_obs = [constraint_obs; max(safety_distance - norm(x-obstacles(j,:)),0)];
end
dist_obs = B1 * sum(constraint_obs);
f = dist_goal + dist_obs;
end

