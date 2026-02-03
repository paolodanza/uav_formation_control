%% STANDARD PSO implementation with no constraints
% Step 1. Initialization
% For each particle 𝑖 = 1, . . . , 𝑁𝑃, do
% (a) Initialize the particle’s position with a uniformly distribution as 𝑃𝑖(0)∼U(LB, UB), where LB and UB represent the lower
% and upper bounds of the search space
% (b) Initialize 𝑝𝑏𝑒𝑠𝑡 to its initial position: 𝑝𝑏𝑒𝑠𝑡(𝑖, 0) = 𝑃𝑖(0).
% (c) Initialize 𝑔𝑏𝑒𝑠𝑡 to the minimal value of the swarm: 𝑔𝑏𝑒𝑠𝑡(0) = argmin𝑓[𝑃𝑖(0)].
% (d) Initialize velocity: 𝑉𝑖 ∼ 𝑈(−|UB − LB|, |UB − LB|).
% Step 2. Repeat until a termination criteria is met
% For each particle 𝑖 = 1, . . . , 𝑁𝑃, do
% (a) Pick random numbers: 𝑟1, 𝑟2 ∼ 𝑈(0,1).
% (b) Update particle’s velocity. See formula (2).
% (c) Update particle’s position. See formula (3).
% (d) If 𝑓[𝑃𝑖(𝑡)] < 𝑓[𝑝𝑏𝑒𝑠𝑡(𝑖, 𝑡)], do
% (i) Update the best known position of particle 𝑖: 𝑝𝑏𝑒𝑠𝑡(𝑖, 𝑡) = 𝑃𝑖(𝑡).
% (ii) If 𝑓[𝑃𝑖(𝑡)] < 𝑓[𝑔𝑏𝑒𝑠𝑡(𝑡)], update the swarm’s best known position: 𝑔𝑏𝑒𝑠𝑡(𝑡) = 𝑃𝑖(𝑡).
% (e) 𝑡 ← (𝑡 + 1);
% Step 3. Output 𝑔𝑏𝑒𝑠𝑡(𝑡) that holds the best found solution.

function [g_best,f_gbest] = PSO_NoConstraint(x,xgoal,obstacles, safety_distance,lb,ub,plot,disp_best)
% INPUT: xgoal(x y z)
%         lb,ub : lower/upper bound di ciascuna variabile
%         plot : plot iterazioni-fitness per una particella
%         disp_best : mostra gbest e fbest trovate
%% Step 0: Parameters

% PSO parameters %
n = 30; % number of particles
nvars = 3; % number of variables
max_iterations = 100; % number of max iterations
w=.5; % inertia (weight of past velocity)
c1=2;c2=2; % acceleration coefficients
epsilon = 0.1; % Stop condition (objective func = 0.01)
LB = lb*ones(1,nvars); UB = ub*ones(1,nvars); % Lower/Upper bound of the search space
%% Step 1: initialization
p_0 = zeros(n,nvars); % initial position of each i particle [x10 y10 z10;       
                     %                                x20 ...]
v_0 = zeros(n,nvars); % initial velocity of each i particle
p_best = zeros(n,nvars); % personal best of each i particle
f_0 = zeros(n,1); % fitness function in initial position for each i particle

for i=1:n
    p0_i = LB + rand(1,3) .* (UB - LB);
    v0_i = -abs(UB - LB) + 2 * abs(UB - LB) .* rand(1, 3);
    p_0(i,:) = p0_i;
    v_0(1,:) = v0_i;
    p_best(i,:) = p0_i;
    f_0(i,:) = objective_function(x+p0_i,xgoal,obstacles, safety_distance);
end
g_best = argmin(p_0,f_0); % global best 
f_gbest = objective_function(x+g_best,xgoal,obstacles, safety_distance);
%% Step 2 : iterations
if(plot)
    figure;
    subplot(1,2,1),hold on, xlabel('iteration'),ylabel('F.O.')
    subplot(1,2,2),hold on, xlabel('x'),ylabel('y'),zlabel('z'),axis([LB;UB])
end
t=1;
while(t<max_iterations)
    for i=1:n
        r1 = rand;
        r2 = rand;
        v_0(i,:) = w*v_0(i,:) + c1*r1*(p_best(i,:)-p_0(i,:)) + c2*r2*(g_best-p_0(i,:)); % Set new velocity
        p_0(i,:) = p_0(i,:) + v_0(i,:); % Compute new position
        p_0(i,:) = max(min(p_0(i,:), UB), LB); % FORCE POSITION IN BOUNDS OF THE SPACE
        f_0(i,:) = objective_function(x+p_0(i,:),xgoal,obstacles, safety_distance); % Compute fitness function
        f_pbest = objective_function(x+p_best(i,:),xgoal,obstacles, safety_distance); % Compute fitness function in current personal best
        
        if(f_0(i,:)<f_pbest)
            p_best(i,:) = p_0(i,:); % Update personal best
            if(f_0(i,:)<f_gbest)
                g_best = p_0(i,:); % Update global best
                f_gbest = objective_function(x+g_best,xgoal,obstacles, safety_distance);
            end
        end
    
    end
    if(plot)
        subplot(1,2,1)
        scatter(t,f_0(1,:),'r','filled'),hold on;
        subplot(1,2,2)
        scatter3(p_0(1,1),p_0(1,2),p_0(1,3),'b'),hold on,view(3);
        pause(.1);
    end

    t=t+1;
    if(f_gbest<epsilon)
        break;
    end
end

if(disp_best)
fprintf("Funzione obiettivo minimizzata in : %.2f %.2f %.2f\n" + ...
    "Valore fitness: %.2f\n",g_best,f_gbest);
end

end