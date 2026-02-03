function drone_trajectory_plot(y,t,x,xref,yref,zref)
% Plots one drone's trajectory
figure(1)
subplot(3,2,1)
plot(t,x(:,1)), title('x'), hold on
plot(t,xref')
subplot(3,2,3)
plot(t,x(:,2)), title('y'), hold on
plot(t,yref')
subplot(3,2,5)
plot(t,x(:,3)), title('z'), hold on
plot(t,zref')

subplot(3,2,2)
plot(t,x(:,7)), title('xdot')
subplot(3,2,4)
plot(t,x(:,8)), title('ydot')
subplot(3,2,6)
plot(t,x(:,9)), title('zdot')

figure(2)
subplot(3,2,1)
plot(t,x(:,4)), title('psi')
subplot(3,2,3)
plot(t,x(:,5)), title('theta')
subplot(3,2,5)
plot(t,x(:,6)), title('phi')

subplot(3,2,2)
plot(t,x(:,10)), title('psi dot')
subplot(3,2,4)
plot(t,x(:,11)), title('theta dot')
subplot(3,2,6)
plot(t,x(:,12)), title('phi dot')

figure(3)
plot3(x(:,1),x(:,2),x(:,3)), hold on
plot3(xref',yref',zref')
xlabel('X'); ylabel('Y'); zlabel('Z'); 
xlim([-10 10])
ylim([-10 10])
zlim([-10 50])
end
