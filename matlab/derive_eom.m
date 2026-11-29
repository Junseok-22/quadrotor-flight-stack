function lin = derive_eom(P, verbose)
%DERIVE_EOM Symbolic quadrotor equations of motion, linearized at hover.
%   lin = derive_eom(P) derives the nonlinear 6-DOF dynamics with ZYX Euler
%   angles and first-order motor lag in terms of symbolic parameters, then
%   substitutes the values in P and linearizes about hover.
%
%   State (16): [p(3); v(3); eta = (phi, theta, psi); w_body(3); Omega(4)]
%   Input (4):  rotor speed commands U
%
%   Returns lin.A, lin.B (rotor-speed inputs), lin.Bv (virtual inputs
%   [dT; tau_x; tau_y; tau_z] through the linearized mixer) and lin.xdot (symbolic).
%   Frames match the sim: world ENU, body FLU, R = Rz(psi) Ry(theta) Rx(phi).
if nargin < 2, verbose = false; end

% ---- symbols (sym() rather than syms: 'py' and 'psi' are taken in MATLAB) ----
vec3 = @(n) [sym([n 'x'], 'real'); sym([n 'y'], 'real'); sym([n 'z'], 'real')];
p = vec3('p'); v = vec3('v'); w = vec3('w');
phi = sym('phi', 'real'); th = sym('theta', 'real'); psi = sym('psi', 'real');
eta = [phi; th; psi];
W = sym(zeros(4, 1)); U = sym(zeros(4, 1));
for i = 1:4
    W(i) = sym(sprintf('Omega%d', i - 1), 'real');   % rotor speed
    U(i) = sym(sprintf('u%d', i - 1), 'real');       % rotor speed command
end
syms m g Jx Jy Jz kf km l tm kw dx dy dz positive
prm = [m, g, Jx, Jy, Jz, kf, km, l, tm, kw, dx, dy, dz];
val = [P.m, P.g, diag(P.J).', P.kf, P.km, P.arm, P.tau_m, P.drag_rot, P.drag_lin];

% ---- model ----
Rx = [1, 0, 0; 0, cos(phi), -sin(phi); 0, sin(phi), cos(phi)];
Ry = [cos(th), 0, sin(th); 0, 1, 0; -sin(th), 0, cos(th)];
Rz = [cos(psi), -sin(psi), 0; sin(psi), cos(psi), 0; 0, 0, 1];
R = Rz * Ry * Rx;                                    % body -> world

% Euler-angle rates from body rates (singular at theta = +-90 deg).
T = [1, sin(phi) * tan(th), cos(phi) * tan(th);
     0, cos(phi),           -sin(phi);
     0, sin(phi) / cos(th), cos(phi) / cos(th)];

a = l / sqrt(sym(2));
sx = [1, 1, -1, -1]; sy = [1, -1, -1, 1];            % FL, FR, RR, RL
spin = sym(P.spin);
fs = sym('f', [4, 1], 'real');                       % per-rotor thrust symbols
tt_f = [sum(fs); a * sy * fs; -a * sx * fs; -(km / kf) * spin * fs];  % [T; tau] = alloc * f
tt = subs(tt_f, fs, kf * W.^2);                      % in terms of rotor speeds
thrust = tt(1);
tau_rot = tt(2:4);
J = diag([Jx, Jy, Jz]);

F_b = [0; 0; thrust] - diag([dx, dy, dz]) * (R.' * v);  % thrust + linear rotor drag
% (Quadratic airframe drag -c|v|v has zero slope at v = 0, so it drops out of A.)
xdot = [v;
        R * F_b / m - [0; 0; g];                     % Newton, world frame
        T * w;                                       % attitude kinematics
        J \ (tau_rot - kw * w - cross(w, J * w));    % Euler's equations
        (U - W) / tm];                               % motor lag
x = [p; v; eta; w; W];

% Symbolic allocation must match the numeric one used everywhere else.
alloc_sym = double(subs(jacobian(tt_f, fs), prm, val));
assert(norm(alloc_sym - P.alloc) < 1e-12, 'symbolic allocation != P.alloc');

% ---- hover linearization ----
W0 = sqrt(m * g / (4 * kf));
x0 = [zeros(12, 1); W0 * ones(4, 1)];
u0 = W0 * ones(4, 1);
assert(all(simplify(subs(xdot, [x; U], [x0; u0])) == 0), 'hover is not an equilibrium');
A_sym = simplify(subs(jacobian(xdot, x), [x; U], [x0; u0]));
B_sym = simplify(subs(jacobian(xdot, U), [x; U], [x0; u0]));

A = double(subs(A_sym, prm, val));
B = double(subs(B_sym, prm, val));

% Linearized mixer: dOmega_i = df_i / (2 kf Omega0), df = alloc^-1 [dT; tau]
M = diag(1 ./ (2 * P.kf * P.w_hover * ones(4, 1))) / P.alloc;
Bv = B * M;

names = {'px','py','pz','vx','vy','vz','phi','theta','psi','wx','wy','wz', ...
         'Omega0','Omega1','Omega2','Omega3'};
lin = struct('A', A, 'B', B, 'Bv', Bv, 'M', M, 'A_sym', A_sym, 'xdot', xdot, ...
             'x', x, 'U', U, 'state_names', {names});

% ---- cross-checks against the per-axis models used for control design ----
s = tf('s');
wgrid = logspace(-1, 3, 60);
Jd = diag(P.J);
check = @(sys, ref, what) assert( ...
    max(abs(squeeze(freqresp(sys, wgrid)) - squeeze(freqresp(ref, wgrid))) ...
        ./ abs(squeeze(freqresp(ref, wgrid)))) < 1e-6, '%s: linear model mismatch', what);
for k = 1:3   % torque -> body rate
    Cw = zeros(1, 16); Cw(9 + k) = 1;
    ref = (1 / Jd(k)) / (s + P.drag_rot / Jd(k)) / (P.tau_m * s + 1);
    check(ss(A, Bv(:, 1 + k), Cw, 0), ref, names{9 + k});
end
Cvz = zeros(1, 16); Cvz(6) = 1;   % collective thrust -> climb rate
check(ss(A, Bv(:, 1), Cvz, 0), (1 / P.m) / (s + P.drag_lin(3) / P.m) / (P.tau_m * s + 1), 'vz');

if verbose
    fprintf('\n=== Nonlinear EOM ===\n');
    fprintf('thrust T = %s\n', char(thrust));
    fprintf('tau_x = %s\ntau_y = %s\ntau_z = %s\n', char(tau_rot(1)), char(tau_rot(2)), char(tau_rot(3)));
    vdot_nodrag = simplify(subs(xdot(4:6), [dx, dy, dz], [0, 0, 0]));
    lbl = {'vx', 'vy', 'vz', 'phi', 'theta', 'psi', 'wx', 'wy', 'wz'};
    for i = 1:3, fprintf('d%s/dt = %s   (drag omitted)\n', lbl{i}, char(subs(vdot_nodrag(i), thrust, sym('T')))); end
    for i = 7:9, fprintf('d%s/dt = %s\n', lbl{i - 3}, char(xdot(i))); end
    tau_s = [sym('tau_x', 'real'); sym('tau_y', 'real'); sym('tau_z', 'real')];
    wdot_print = simplify(J \ (tau_s - kw * w - cross(w, J * w)));
    for i = 1:3, fprintf('d%s/dt = %s\n', lbl{6 + i}, char(wdot_print(i))); end
    fprintf('dOmega_i/dt = (u_i - Omega_i)/tm\n');

    fprintf('\n=== Linearized at hover, Omega0 = sqrt(m g / (4 kf)) = %.2f rad/s ===\n', P.w_hover);
    fprintf('dvx/dtheta = %s,  dvy/dphi = %s   (tilt -> horizontal acceleration)\n', ...
            char(A_sym(4, 8)), char(A_sym(5, 7)));
    fprintf('dwx/dOmega0 = %s\n', char(A_sym(10, 13)));
    fprintf('dwz/dOmega0 = %s\n', char(A_sym(12, 13)));
    fprintf('Per-axis plants (verified against the Jacobian):\n');
    fprintf('  tau -> w   = (1/J) / (s + kw/J) / (tm s + 1),   w -> angle = 1/s\n');
    fprintf('  T   -> vz  = (1/m) / (s + dz/m) / (tm s + 1)\n');
end
end
