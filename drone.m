classdef drone
    
    properties
        dt; % sample time
        m; % mass of the drone
        Jxx;
        Jyy;
        Jzz; %% Inertia components
        sys;
        initial_position;
        trajectory;
        obstacles; %% List of obstacles' position (x,y,z)
    end
    
    methods
        function obj = drone(dt,m,Jxx,Jyy,Jzz,x0)
            obj.dt = dt;
            obj.m = m;
            obj.Jxx = Jxx;
            obj.Jyy = Jyy;
            obj.Jzz = Jzz;
            obj.initial_position = x0;
            obj.sys = drone_model(obj.dt,obj.m,obj.Jxx,obj.Jyy,obj.Jzz);
            % obj.obstacles = ... qualcosa che dipende da x0
        end
        
        function obj = follow_trajectory(obj,dt,t_discrete,desired_trajectory)
            [~,~,obj.trajectory] = drone_trajectory_control(dt,t_discrete,obj.sys,obj.initial_position,desired_trajectory);
        end

        function x_state = getX(obj)
            x_state = obj.trajectory(:,1);
        end
        function y_state = getY(obj)
            y_state = obj.trajectory(:,2);
        end        
        function z_state = getZ(obj)
            z_state = obj.trajectory(:,3);
        end        
    end
end

