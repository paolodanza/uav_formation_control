function x_min = argmin(x,f)
% returns argmin(f)
[~,min_index]=min(f);
x_min = x(min_index,:);
end