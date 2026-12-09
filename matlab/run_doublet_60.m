%% RUN_DOUBLET_60  Elevator doublet response starting from 60 m/s trim
%  Initial condition = trim state at TAS=60 m/s, h=5000 ft (from trim_c182.m)
%  Elevator doublet: -5 deg for 1s, then +5 deg for 1s, added on top of
%  the trim elevator angle. Throttle held at trim value throughout.
clear; clc; close all;

p = c182_params();

%% ---- Trim condition @ V=60 m/s, h=5000 ft (from trim_c182.m results) ----
V0       = 60;                    % m/s, TAS
alpha0   = deg2rad(0.9879);        % trim AoA
theta0   = alpha0;                % gamma = 0 -> theta = alpha
de_trim  = deg2rad(1.5029);       % trim elevator
dth_trim = 0.5496;                 % trim throttle
h0       = 5000 * 0.3048;         % m

u0 = V0*cos(alpha0);
w0 = V0*sin(alpha0);
q0 = 0;
x0 = [u0; w0; q0; theta0; 0; h0];

%% ---- Elevator doublet command (perturbation added to trim) ----
elev_doublet = @(t) de_trim + deg2rad(+2)*(t>=1 & t<2) + deg2rad(-2)*(t>=2 & t<3);
throttle_cmd = @(t) dth_trim;   % held constant at trim

%% ---- Integrate ----
tspan = [0 20];
[t, X] = ode45(@(t,x) eom(t, x, elev_doublet(t), throttle_cmd(t), p), tspan, x0);

%% ---- Recover diagnostic variables at each time step ----
N = length(t);
TAS   = zeros(N,1); AoA   = zeros(N,1); theta = zeros(N,1);
gamma = zeros(N,1); qbar  = zeros(N,1); CL    = zeros(N,1);
CD    = zeros(N,1); Cm    = zeros(N,1); de_deg= zeros(N,1);

for i = 1:N
    u = X(i,1); w = X(i,2); q = X(i,3); th = X(i,4); h = X(i,6);
    de = elev_doublet(t(i));
    dth = throttle_cmd(t(i));

    V = sqrt(u^2+w^2); V2 = u^2+w^2;
    alpha = atan2(w,u);
    rho = p.rho0*exp(-h/8500);
    qb  = 0.5*rho*V^2;
    qc2V = q*p.cbar/(2*max(V,1e-6));

    CL_stat = p.CL0+p.CLa*alpha+p.CLde*de+p.CLq*qc2V;
    CD_stat = p.CD0 + CL_stat^2/(pi*p.e_osw*p.AR);
    X0 = qb*p.S*(-CD_stat*cos(alpha)+CL_stat*sin(alpha));
    Z0 = qb*p.S*(-CD_stat*sin(alpha)-CL_stat*cos(alpha));

    CL_adot_der = p.CLadot*p.cbar/(2*max(V,1e-6));
    CD_adot_der = (2*CL_stat/(pi*p.e_osw*p.AR))*CL_adot_der;
    X_adot = qb*p.S*(-CD_adot_der*cos(alpha)+CL_adot_der*sin(alpha));
    Z_adot = qb*p.S*(-CD_adot_der*sin(alpha)-CL_adot_der*cos(alpha));

    num = (u*Z0-w*X0)/p.m + q*V2 + p.g*(u*cos(th)+w*sin(th));
    den = V2 - (u*Z_adot-w*X_adot)/p.m;
    if abs(den) < 1e-3
        den = sign(den+eps)*1e-3;
    end
    adot = num/den;

    CLadot_term = p.CLadot*adot*p.cbar/(2*max(V,1e-6));
    Cmadot_term = p.Cmadot*adot*p.cbar/(2*max(V,1e-6));

    TAS(i)   = V;
    AoA(i)   = rad2deg(alpha);
    theta(i) = rad2deg(th);
    gamma(i) = theta(i) - AoA(i);
    qbar(i)  = qb;
    CL(i)    = p.CL0+p.CLa*alpha+p.CLq*qc2V+CLadot_term+p.CLde*de;
    CD(i)    = p.CD0 + CL(i)^2/(pi*p.e_osw*p.AR);
    Cm(i)    = p.Cm0+p.Cma*alpha+p.Cmq*qc2V+Cmadot_term+p.Cmde*de;
    de_deg(i)= rad2deg(de);
end

x_pos = X(:,5);
h_pos = X(:,6);

save('doublet60_output.mat','t','X','TAS','AoA','theta','gamma','qbar','CL','CD','Cm','de_deg','x_pos','h_pos');

%% ---- Plot trim/response variables vs time ----
figure('Name','Elevator Doublet Response @ 60 m/s trim');
subplot(3,3,1); plot(t,TAS,'LineWidth',1.2); ylabel('TAS (m/s)'); grid on;
subplot(3,3,2); plot(t,AoA,'LineWidth',1.2); ylabel('\alpha (deg)'); grid on;
subplot(3,3,3); plot(t,theta,'LineWidth',1.2); ylabel('\theta (deg)'); grid on;
subplot(3,3,4); plot(t,gamma,'LineWidth',1.2); ylabel('\gamma (deg)'); grid on;
subplot(3,3,5); plot(t,qbar,'LineWidth',1.2); ylabel('qbar (Pa)'); grid on;
subplot(3,3,6); plot(t,CL,'LineWidth',1.2); ylabel('C_L'); grid on;
subplot(3,3,7); plot(t,CD,'LineWidth',1.2); ylabel('C_D'); xlabel('time (s)'); grid on;
subplot(3,3,8); plot(t,Cm,'LineWidth',1.2); ylabel('C_m'); xlabel('time (s)'); grid on;
subplot(3,3,9); plot(t,de_deg,'LineWidth',1.2); ylabel('\delta_e (deg)'); xlabel('time (s)'); grid on;
sgtitle('Cessna 182 - Elevator Doublet Response (V_0=60 m/s, h_0=5000 ft)');

%% ---- Position plot ----
figure('Name','Aircraft Position');
subplot(2,1,1); plot(x_pos, h_pos, 'b','LineWidth',1.4); grid on; axis equal;
xlabel('x (m)'); ylabel('h (m)'); title('Vertical profile (x - h)');

subplot(2,1,2);
plot(t, x_pos, 'LineWidth',1.2); hold on;
plot(t, h_pos - h0, 'LineWidth',1.2); grid on;
legend('x_{pos} (m)','\Deltah (m)','Location','best');
xlabel('time (s)'); title('Downrange distance and altitude deviation vs time');

%% ---- Simple aircraft-motion animation (reuses same style as animate.m) ----
figure('Name','Aircraft Motion Animation'); hold on; grid on; axis equal;
xlabel('x (m)'); ylabel('h (m)');
title('Cessna 182 - Doublet Maneuver Trajectory');
xlim([min(x_pos) max(x_pos)+50]);
ylim([min(h_pos)-50 max(h_pos)+50]);
plot(x_pos, h_pos, 'b--');

L = 15;
body = [ L 0; -L/2  L/3; -L/2 -L/3; L 0];
hAC = fill(body(:,1), body(:,2), 'r');

for k = 1:5:N
    th = X(k,4);
    R = [cos(th) -sin(th); sin(th) cos(th)];
    pts = (R*body')' + [x_pos(k) h_pos(k)];
    set(hAC, 'XData', pts(:,1), 'YData', pts(:,2));
    drawnow;
    pause(0.02);
end

disp('Simulation complete.');