function [obst] = make_tower(x_pos,y_pos,high)
    obst = [];
    for i=1:(high*2)
        obst = [obst; [x_pos y_pos i/2]];
    end
end

