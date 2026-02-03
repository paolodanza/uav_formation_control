function trajectory = path_planning(x_start, x_target, obstacles, step_size, max_iterations, safety_distance)
    % Opzioni PSO
    options = optimoptions('particleswarm', ...
        'SwarmSize', 30, ...
        'MaxIterations', 50, ...
        'Display', 'off');

    epsilon = 0.5; % soglia arresto
    x_uav = x_start;
    trajectory = x_uav; % inizializza traiettoria
    iter = 0;

    % Plot iniziale
    figure; hold on; grid on;
    plot3(x_target(1), x_target(2), x_target(3), 'bo', 'MarkerSize', 10, 'MarkerFaceColor', 'b');

    for i = 1:size(obstacles, 1)
        scatter3(obstacles(i,1), obstacles(i,2), obstacles(i,3), 100, 'k', 'filled');
    end


    % Loop principale
    while norm(x_uav - x_target) > epsilon && iter < max_iterations
        iter = iter + 1;

        direction = particleswarm(@(dir) path_cost(x_uav + dir, x_target, obstacles, safety_distance), ...
            3, -step_size * ones(1,3), step_size * ones(1,3), options);

        x_uav = x_uav + direction;
        trajectory(end+1, :) = x_uav;

        scatter3(x_uav(1), x_uav(2), x_uav(3), 30, 'r', 'filled');
        pause(0.1);

        fprintf('Iter %d: UAV in (%.2f, %.2f, %.2f), distanza = %.2f\n', ...
            iter, x_uav(1), x_uav(2), x_uav(3), norm(x_uav - x_target));
    end

    % Risultato finale
    fprintf('Obiettivo raggiunto in %d iterazioni!\n', iter);
    plot3(trajectory(:,1), trajectory(:,2), trajectory(:,3), 'r-', 'LineWidth', 2);
    xlabel('X'); ylabel('Y'); zlabel('Z');
    title('Percorso UAV con ostacoli');
    view(3);
    axis equal;
end
