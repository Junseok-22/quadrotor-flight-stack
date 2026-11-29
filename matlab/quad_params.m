function P = quad_params()
%QUAD_PARAMS Vehicle model and loop-rate parameters.
%   Must match the C++ sim defaults (sim/include/qsim/quadrotor.hpp). The values
%   are written into control/include/qr_ctrl_gains.h by design_attitude.m, and a
%   unit test (sim/test/test_design_params.cpp) fails if the two drift apart.

% Rigid body
P.m = 1.0;                              % [kg]
P.g = 9.80665;                          % [m/s^2]
P.J = diag([0.0082, 0.0082, 0.0149]);   % [kg m^2]

% Rotors (X config, body FLU). Order: 0 FL (CW), 1 FR (CCW), 2 RR (CW), 3 RL (CCW)
P.arm = 0.17;                           % CoM to hub [m]
P.kf = 6.8e-6;                          % thrust coefficient [N/(rad/s)^2]
P.km = 1.1e-7;                          % drag-torque coefficient [N m/(rad/s)^2]
P.tau_m = 0.03;                         % motor time constant [s]
P.w_max = 1100;                         % [rad/s]
P.spin = [-1, 1, -1, 1];                % +1 = CCW seen from above
a = P.arm / sqrt(2);
P.rotor_xy = [a, a; a, -a; -a, -a; -a, a];

% Drag
P.drag_lin = [0.25, 0.25, 0.10];        % body-frame rotor drag [N/(m/s)]
P.drag_quad = 0.02;                     % [N/(m/s)^2]
P.drag_rot = 1e-4;                      % [N m/(rad/s)]

% Allocation: [T; tau_x; tau_y; tau_z] = alloc * [f0; f1; f2; f3]
P.alloc = [ones(1, 4);
           P.rotor_xy(:, 2).';
           -P.rotor_xy(:, 1).';
           -P.spin * P.km / P.kf];
P.w_hover = sqrt(P.m * P.g / (4 * P.kf));

% Controller timing
P.rate_hz = 1000;                       % rate loop
P.att_hz = 250;                         % attitude loop
P.gyro_lpf_hz = 100;                    % first-order gyro low-pass cutoff
end
