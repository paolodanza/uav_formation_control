function Drone_sys = drone_model(dt,m,Jxx,Jyy,Jzz)

g = 9.81;

A = [eye(6) [eye(3)*dt;zeros(3)] [zeros(3);0 0 dt;0 dt 0;dt 0 0];
    zeros(6,4) [-dt*g 0 0 0 0 0]' [0 -dt*g 0 0 0 0]' eye(6)];
B = [zeros(8,4); 
    -dt/m 0 0 0;
    0 dt/Jxx 0 0;
    0 0 dt/Jyy 0;
    0 0 0 dt/Jzz];
C = eye(12);
D = 0;
Drone_sys = ss(A,B,C,D,dt);
Drone_sys.StateName(1:12) = {'x','y','z','psi','theta','phi','x_dot','y_dot','z_dot','psi_dot','theta_dot','phi_dot',};
Drone_sys.InputName(1:4) = {'thrust','pitch','roll','yaw'};

end