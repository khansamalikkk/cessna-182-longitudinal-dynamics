% Linearization of C182 Longitudinal Model
% Trim: V = 60 m/s, h = 5000 ft

clear
clc

%% Aircraft parameters
p = c182_params();

%% Trim Condition 

V0       = 60;                       % m/s
alpha0   = deg2rad(0.9879);          % rad
theta0   = alpha0;                   % level flight
de_trim  = deg2rad(1.5029);          % rad
dth_trim = 0.65;                     % Constant throttle
h0       = 5000*0.3048;              % m

u0 = V0*cos(alpha0);
w0 = V0*sin(alpha0);
q0 = 0;

xpos0 = 0;

Xtrim = [u0;
         w0;
         q0;
         theta0;
         xpos0;
         h0];

% Numerical Jacobian

nx = length(Xtrim);

A = zeros(nx);
B = zeros(nx,1);

eps = 1e-6;

% Compute A matrix 

for i = 1:nx

    dx = zeros(nx,1);
    dx(i) = eps;

    fp = eom(0,Xtrim+dx,de_trim,dth_trim,p);
    fm = eom(0,Xtrim-dx,de_trim,dth_trim,p);

    A(:,i) = (fp-fm)/(2*eps);

end

% Compute B matrix 

fp = eom(0,Xtrim,de_trim+eps,dth_trim,p);
fm = eom(0,Xtrim,de_trim-eps,dth_trim,p);

B = (fp-fm)/(2*eps);

C = eye(6);

D = zeros(6,1);

% State Space Model

sys = ss(A,B,C,D);

% Display

disp('---------------------------------------')
disp('State Vector')
disp('[u  w  q  theta  x  h]^T')

disp('---------------------------------------')
disp('Input')
disp('delta_e')

disp('---------------------------------------')
disp('A Matrix')
disp(A)

disp('---------------------------------------')
disp('B Matrix')
disp(B)

disp('---------------------------------------')
disp('C Matrix')
disp(C)

disp('---------------------------------------')
disp('D Matrix')
disp(D)

disp('---------------------------------------')
disp('State Space Model')

sys
eig(A)

tranfc = minreal(tf(sys))