%% TRIM_C182  Steady, level-flight trim solver
%  Solves for [alpha, delta_e, throttle] at each TAS and fixed altitude
%  using fsolve (Newton-type nonlinear solver), seeded with an
%  analytical small-angle initial guess.
clear; clc;

p = c182_params();

h_ft = 5000;
h = h_ft * 0.3048;          % m
rho = p.rho0 * exp(-h/8500); % ISA exponential approx (matches eom.m)
W = p.m * p.g;

TAS_list = [30 40 50 60 70 80];  % m/s -- change to your required speeds
results = zeros(numel(TAS_list), 10);

opts = optimoptions('fsolve','Display','off');

for i = 1:numel(TAS_list)
    V = TAS_list(i);
    qbar = 0.5*rho*V^2;

    %% Analytical initial guess (Method 1)
    CL_trim = W/(qbar*p.S);
    denom = p.CLa - p.CLde*p.Cma/p.Cmde;
    numer = CL_trim - p.CL0 + p.CLde*p.Cm0/p.Cmde;
    alpha0 = numer/denom;
    de0 = -(p.Cm0 + p.Cma*alpha0)/p.Cmde;
    CD0_ = p.CD0 + CL_trim^2/(pi*p.e_osw*p.AR);
    D0 = qbar*p.S*CD0_;
    dth0 = D0*V*p.rho0/(p.eta_p*p.Pmax*rho);
    x0 = [alpha0; de0; dth0];

    %% Numerical refinement (Method 2: fsolve)
    f = @(x) trim_residuals(x, V, qbar, W, rho, p);
    [x, ~, exitflag] = fsolve(f, x0, opts);

    alpha = x(1); de = x(2); dth = x(3);
    theta = alpha;      % since gamma = 0 for level flight
    gamma = theta - alpha;
    CL = p.CL0 + p.CLa*alpha + p.CLde*de;
    CD = p.CD0 + CL^2/(pi*p.e_osw*p.AR);
    Cm = p.Cm0 + p.Cma*alpha + p.Cmde*de;

    results(i,:) = [V, rad2deg(alpha), rad2deg(theta), rad2deg(gamma), ...
                     qbar, CL, CD, Cm, rad2deg(de), dth];

    if exitflag <= 0 || dth > 1 || dth < 0
        warning('TAS=%d m/s: trim may be infeasible (throttle=%.2f, exitflag=%d)', V, dth, exitflag);
    end
end

%% Display table
T = array2table(results, 'VariableNames', ...
    {'TAS','alpha_deg','theta_deg','gamma_deg','qbar','CL','CD','Cm','de_deg','throttle'});
disp(T);

%% Residual function
function f = trim_residuals(x, V, qbar, W, rho, p)
    alpha = x(1); de = x(2); dth = x(3);
    CL = p.CL0 + p.CLa*alpha + p.CLde*de;
    CD = p.CD0 + CL^2/(pi*p.e_osw*p.AR);
    Cm = p.Cm0 + p.Cma*alpha + p.Cmde*de;
    L = qbar*p.S*CL;
    D = qbar*p.S*CD;
    Pavail = dth*p.Pmax*(rho/p.rho0);
    T = p.eta_p*Pavail/max(V,1e-3);
    f(1) = L + T*sin(alpha) - W;
    f(2) = T*cos(alpha) - D;
    f(3) = Cm;
end
