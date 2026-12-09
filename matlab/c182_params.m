function p = c182_params()
% C182_PARAMS  Cessna 182 aircraft & simulation parameters
%   Replace the placeholder values below with YOUR given data
%   (14 stability derivatives, S, cbar, b, mass, Ixx, Iyy, Izz, Ixz).

%% Mass / inertia properties
p.m    = 1202;      % kg, aircraft mass
p.Iyy  = 1825;      % kg*m^2, pitch moment of inertia
p.Ixx  = 1285;       % kg*m^2 (not used in 3-DOF, kept for reference)
p.Izz  = 2667;       % kg*m^2 (not used in 3-DOF, kept for reference)
p.Ixz  = 0;          % kg*m^2 (not used in 3-DOF, kept for reference)

%% Geometry
p.S    = 16.2;       % m^2, wing reference area
p.cbar = 1.49;        % m, mean aerodynamic chord
p.b    = 11;       % m, wingspan
p.AR   = p.b^2 / p.S; % aspect ratio

%% 14 longitudinal stability & control derivatives (REPLACE WITH GIVEN DATA)
p.CL0    = 0.307;
p.CLa    = 4.41;      % per rad
p.CLq    = 3.90;      % per rad (nondimensional, times qbar_c = q*cbar/2V)
p.CLadot = 1.70;      % per rad
p.CLde   = 0.43;      % per rad

p.CD0    = 0.0270;
p.CDa    = 0.121;      % per rad (used only if you have this instead of drag polar)
p.e_osw  = 0.80;       % Oswald efficiency factor (for induced drag form)

p.Cm0    = 0.04;
p.Cma    = -0.613;     % per rad
p.Cmq    = -12.4;    % per rad
p.Cmadot = -7.27;     % per rad
p.Cmde   = -1.122;     % per rad

%% Environment / trim
p.g      = 9.81;      % m/s^2
p.h0     = 1500;      % m, initial altitude
p.V0     = 62;         % m/s, trim airspeed (~120 KTAS cruise)
p.theta0 = 0.02;       % rad, trim pitch angle

%% Propulsion (Lycoming O-540 class engine, literature-based assumption)
p.Pmax   = 172000;    % W, ~230 hp max engine power
p.eta_p  = 0.80;       % propeller efficiency (typical fixed-pitch GA value)
p.rho0   = 1.225;      % kg/m^3, sea-level density (ISA)

end
