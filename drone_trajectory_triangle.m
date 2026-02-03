function [state_ref1,state_ref2,state_ref3] = drone_trajectory_triangle(state_ref,theta,L)
%Ogni colonna del seguente vettore rappresenta il vettore posizione del
%punto D in un instante temporale diverso
R = L/sqrt(3);
% pOD = [state_ref(:,1) state_ref(:,2) state_ref(:,3)]'; 
pOD = state_ref;
pOD = pOD(:,1:3);

% Rz_theta_D = [cos(theta) -sin(theta) 0;
%              sin(theta) cos(theta) 0;
%              0           0          1];

r31_D = [-R*sin(theta); R*cos(theta); 0*ones(1,length(theta))];
r11_D = [-(sqrt(3)/2)*R*cos(theta)+(1/2)*R*sin(theta);-(sqrt(3)/2)*R*sin(theta)-(1/2)*R*cos(theta); 0*ones(1,length(theta))];
r21_D = [(sqrt(3)/2)*R*cos(theta)+(1/2)*R*sin(theta);(sqrt(3)/2)*R*sin(theta)-(1/2)*R*cos(theta); 0*ones(1,length(theta))];

% r31_D = [0*ones(lenght(state_ref(:,1)),1) R*ones(lenght(state_ref(:,1)),1) 0*ones(lenght(state_ref(:,1)),1)]';
% r11_D = [(-sqrt(3)/2)*ones(lenght(state_ref(:,1)),1) -0.5*ones(lenght(state_ref(:,1)),1) 0*ones(lenght(state_ref(:,1)),1)]';
% r21_D = [(sqrt(3)/2)*ones(lenght(state_ref(:,1)),1) 0.5*ones(lenght(state_ref(:,1)),1) 0*ones(lenght(state_ref(:,1)),1)]';

% r3_ruotato_d = Rz_theta * r3_ruotato_d1;
% r1_ruotato_d = Rz_theta * r1_ruotato_d1;
% r2_ruotato_d = Rz_theta * r2_ruotato_d1;
% 
% r3_ruotato_I = r3_ruotato_d + rOD;
% r1_ruotato_I = r1_ruotato_d + rOD;
% r2_ruotato_I = r2_ruotato_d + rOD;

po3 = pOD + r31_D';
po1 = pOD + r11_D';
po2 = pOD + r21_D';

state_ref1 = po1;
state_ref2 = po2;
state_ref3 = po3;


end

