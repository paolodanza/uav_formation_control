function [y,t,x] = drone_trajectory_control(dt,t_discrete,drone_sys,x0,state_ref)

% LQR 
Q = drone_sys.C'*drone_sys.C;
Q(1,1)=100; Q(2,2)=100; Q(3,3)=100;
R = 1;

[K,S,p] = dlqr(drone_sys.A,drone_sys.B,Q,R); % Compute state feedback matrix
Ak = drone_sys.A-drone_sys.B*K;
Bk = drone_sys.B*K;
sys_cl = ss(Ak,Bk,drone_sys.C,0,dt); % Closed loop system

[y,t,x] = lsim(sys_cl,state_ref,t_discrete,x0);
end

