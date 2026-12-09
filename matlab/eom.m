function dx = eom(t, x, de, dth, p)
% EOM  3-DOF longitudinal equations of motion for the Cessna 182
%   x = [u; w; q; theta; x_pos; h]
%   de  = elevator deflection (rad)
%   dth = throttle fraction (0-1)
%   p   = parameter struct from c182_params()

u = x(1); w = x(2); q = x(3); theta = x(4); h = x(6);

V = sqrt(u^2 + w^2);
alpha = atan2(w, u);


%% --- Atmosphere (ISA exponential approximation) ---
rho = p.rho0 * exp(-h / 8500);
qbar = 0.5 * rho * V^2;
%% --- Compute adot explicitly (solve algebraic loop) ---
V2 = u^2 + w^2;
qc2V = q * p.cbar / (2 * max(V, 1e-6));   % already computed later, move up

% Static part of CL and CD (without adot)
CL_stat = p.CL0 + p.CLa*alpha + p.CLde*de + p.CLq*qc2V;
CD_stat = p.CD0 + CL_stat^2 / (pi * p.e_osw * p.AR);

% Aerodynamic forces without adot contribution
X0 = qbar * p.S * (-CD_stat*cos(alpha) + CL_stat*sin(alpha));
Z0 = qbar * p.S * (-CD_stat*sin(alpha) - CL_stat*cos(alpha));

% Derivatives of CL and CD w.r.t. adot
CL_adot_der = p.CLadot * p.cbar / (2 * max(V,1e-6));
CD_adot_der = (2 * CL_stat / (pi * p.e_osw * p.AR)) * CL_adot_der;

% Force sensitivities w.r.t. adot
X_adot = qbar * p.S * (-CD_adot_der*cos(alpha) + CL_adot_der*sin(alpha));
Z_adot = qbar * p.S * (-CD_adot_der*sin(alpha) - CL_adot_der*cos(alpha));

% Compute adot from the resolved algebraic equation
num = (u*Z0 - w*X0)/p.m + q*V2 + p.g*(u*cos(theta) + w*sin(theta));
den = V2 - (u*Z_adot - w*X_adot)/p.m;

adot = num / den;


%% --- Aerodynamic coefficients ---
qc2V = q * p.cbar / (2*max(V,1e-6));

CL = p.CL0 + p.CLa*alpha + (p.CLq*qc2V) + p.CLadot*adot*p.cbar/(2*max(V,1e-6)) + p.CLde*de;
CD = p.CD0 + CL^2 / (pi * p.e_osw * p.AR);
Cm = p.Cm0 + p.Cma*alpha + (p.Cmq*qc2V) + p.Cmadot*adot*p.cbar/(2*max(V,1e-6)) + p.Cmde*de;

Xaero = qbar * p.S * (-CD*cos(alpha) + CL*sin(alpha));
Zaero = qbar * p.S * (-CD*sin(alpha) - CL*cos(alpha));
Maero = qbar * p.S * p.cbar * Cm;

%% --- Thrust (power-based propeller model) ---
Pavail = dth * p.Pmax * (rho / p.rho0);
T = p.eta_p * Pavail / max(V, 5);   % avoid singularity at low airspeed

%% --- Total forces / moment ---
X = Xaero + T;
Z = Zaero;
M = Maero;

%% --- Newton-Euler equations (body axes) ---
udot = X/p.m - q*w - p.g*sin(theta);
wdot = Z/p.m + q*u + p.g*cos(theta);
qdot = M/p.Iyy;
thetadot = q;

%% --- Kinematics (earth axes) ---
xdot = u*cos(theta) + w*sin(theta);
hdot = u*sin(theta) - w*cos(theta);

dx = [udot; wdot; qdot; thetadot; xdot; hdot];
end
