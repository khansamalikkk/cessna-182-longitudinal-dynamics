%% ANIMATE  Simple 2D visualization of Cessna 182 3-DOF motion
% Run run_sim.m first (or this loads sim_output.mat if present)

if ~exist('X','var') || ~exist('t','var')
    load('sim_output.mat', 't', 'X');
end

figure('Name','Cessna 182 Trajectory Animation'); hold on; grid on; axis equal;
xlabel('x (m)'); ylabel('h (m)');
title('Cessna 182 - 3DOF Longitudinal Trajectory');
xlim([min(X(:,5)) max(X(:,5))+50]);
ylim([min(X(:,6))-50 max(X(:,6))+50]);

plot(X(:,5), X(:,6), 'b--'); % full flight path

% Simple triangular aircraft icon (nose-right convention, scaled for visibility)
L = 15; % icon half-length (m)
body = [ L 0; -L/2  L/3; -L/2 -L/3; L 0];

hAC = fill(body(:,1), body(:,2), 'r');

for k = 1:5:length(t)
    th = X(k,4); % pitch angle theta
    R = [cos(th) -sin(th); sin(th) cos(th)];
    pts = (R*body')' + [X(k,5) X(k,6)];
    set(hAC, 'XData', pts(:,1), 'YData', pts(:,2));
    drawnow;
    pause(0.02);
end
