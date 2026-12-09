%% RUN_SIM  Cessna 182 3-DOF longitudinal simulation
clear; clc; close all;

p = c182_params();

%% Initial conditions
u0 = p.V0 * cos(p.theta0);
w0 = p.V0 * sin(p.theta0);
q0 = 0;
x0 = [u0; w0; q0; p.theta0; 0; p.h0];

%% Control inputs (elevator doublet + constant throttle)
elevator = @(t) deg2rad(2)*(t>2 & t<3) - deg2rad(2)*(t>=3 & t<4);
throttle = @(t) 0.65;

%% Integrate
tspan = [0 300];
[t, X] = ode45(@(t,x) eom(t, x, elevator(t), throttle(t), p), tspan, x0);

%% Save for animation script
save('sim_output.mat', 't', 'X');

%% Plot states
figure('Name','Cessna 182 3-DOF Response');
subplot(3,2,1); plot(t, X(:,1)); ylabel('u (m/s)'); grid on;
subplot(3,2,2); plot(t, X(:,2)); ylabel('w (m/s)'); grid on;
subplot(3,2,3); plot(t, rad2deg(X(:,3))); ylabel('q (deg/s)'); grid on;
subplot(3,2,4); plot(t, rad2deg(X(:,4))); ylabel('\theta (deg)'); grid on;
subplot(3,2,5); plot(t, X(:,5)); ylabel('x (m)'); xlabel('time (s)'); grid on;
subplot(3,2,6); plot(t, X(:,6)); ylabel('h (m)'); xlabel('time (s)'); grid on;
sgtitle('Cessna 182 - 3DOF Longitudinal Response to Elevator Doublet');

disp('Simulation complete. Run animate.m to visualize aircraft motion.');