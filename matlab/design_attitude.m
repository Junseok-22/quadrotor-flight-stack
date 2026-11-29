function design_attitude()
%DESIGN_ATTITUDE Rate + attitude loop design for the quadrotor at hover.
%
%   Cascade per axis (roll, pitch, yaw):
%     attitude P (250 Hz):  w_ref = Kp_att * (angle_ref - angle)
%     rate PID  (1 kHz):    alpha = Kp e + Ki int(e) - Kd d/dt(w_f)   (D on measurement)
%                           torque = J * alpha  -> mixer -> motors
%   Plant per axis (from derive_eom): w/alpha = 1/(s + kw/J) * 1/(tau_m s + 1),
%   plus a first-order gyro low-pass and 1.5-sample loop delays (ZOH + compute).
%
%   Writes:
%     docs/control/*.png               Bode / step plots
%     docs/control/margins.md          margins and step metrics (generated)
%     docs/control/roll_step_ref.csv   10 deg roll step reference for the C port
%     control/include/qr_ctrl_gains.h  gains + the model they were designed for
%
%   Fails (assert) if any loop misses the specs below.

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
outdir = fullfile(root, 'docs', 'control');
if ~exist(outdir, 'dir'), mkdir(outdir); end

P = quad_params();
derive_eom(P, true);   % prints the EOM and verifies the per-axis plants below

s = tf('s');
Td_rate = 1.5 / P.rate_hz;    % ZOH (Ts/2) + one sample of compute latency
Td_att = 1.5 / P.att_hz;
F = 1 / (s / (2 * pi * P.gyro_lpf_hz) + 1);

names = {'roll', 'pitch', 'yaw'};
Jd = diag(P.J);
rate_wc = [40, 40, 12];          % rate-loop crossover targets [rad/s]
att_wc = [10, 10, 2.5];          % attitude-loop crossover targets [rad/s]
d_lpf_hz = 80;                   % D-term filter cutoff floor (pidtune tends to pick ~kHz)
rate_type = {'PIDF', 'PIDF', 'PI'};
step_deg = 10;
tau_max = available_torque(P);

spec = struct('pm', 45, 'gm', 6, 'ms', 2.0, 'torque_frac', 0.8);

res = struct([]);
for k = 1:3
    % ---- rate loop ----
    G = tf(1, [1, P.drag_rot / Jd(k)]) * tf(1, [P.tau_m, 1]);
    G.InputDelay = Td_rate;
    C = pidtune(G * F, rate_type{k}, rate_wc(k), pidtuneOptions('PhaseMargin', 60));
    Kp = C.Kp; Ki = C.Ki; Kd = C.Kd; Tf = C.Tf;
    if Kd > 0, Tf = max(Tf, 1 / (2 * pi * d_lpf_hz)); end   % margins below use this Tf
    Cpi = Kp + Ki / s;
    if Kd > 0, Dt = Kd * s / (Tf * s + 1); else, Dt = tf(0); end
    Lr = (Cpi + Dt) * G * F;
    Tr = feedback(G, (Cpi + Dt) * F) * Cpi;          % w_ref -> w (D on measurement)

    % Discrete check of the 1 kHz loop: Tustin controller + filter, ZOH plant, z^-1 compute.
    Ts = 1 / P.rate_hz;
    G0 = G; G0.InputDelay = 0;
    z = tf('z', Ts);
    Lr_d = c2d(Cpi + Dt, Ts, 'tustin') * c2d(G0, Ts, 'zoh') * c2d(F, Ts, 'tustin') / z;

    % ---- attitude loop (rate loop closed) ----
    Ga = Tr / s * tf(1, 1, 'InputDelay', Td_att);
    Ka = pidtune(Ga, 'P', att_wc(k));
    Kpa = Ka.Kp;
    La = Kpa * Ga;

    % ---- full cascade, for step responses and actuator effort ----
    Gc = G;   Gc.InputName = 'alpha';  Gc.OutputName = 'w';
    Fc = F;   Fc.InputName = 'w';      Fc.OutputName = 'wm';
    Cr = [Cpi, -(Cpi + Dt)]; Cr.InputName = {'w_ref', 'wm'}; Cr.OutputName = 'alpha';
    Ic = 1 / s; Ic.InputName = 'w';   Ic.OutputName = 'ang';
    Ca = ss([Kpa, -Kpa]); Ca.OutputDelay = Td_att;
    Ca.InputName = {'ang_ref', 'ang'}; Ca.OutputName = 'w_ref';
    CL = connect(Gc, Fc, Cr, Ic, Ca, 'ang_ref', {'ang', 'w', 'alpha'});

    t = (0:1e-3:(1.0 + 2.0 * (k == 3)))';
    y = step(CL * deg2rad(step_deg), t);
    ang = rad2deg(y(:, 1)); torque = Jd(k) * y(:, 3);
    si = stepinfo(ang, t, step_deg, 'SettlingTimeThreshold', 0.02);

    r.name = names{k};
    r.Kp = Kp; r.Ki = Ki; r.Kd = Kd; r.Tf = Tf; r.Kpa = Kpa;
    r.Lr = Lr; r.Tr = Tr; r.La = La; r.Lr_d = Lr_d;
    r.rate = loop_metrics(Lr);  r.rate_d = loop_metrics(Lr_d);  r.att = loop_metrics(La);
    r.t = t; r.ang = ang; r.w = y(:, 2); r.torque = torque;
    r.step = si; r.torque_peak = max(abs(torque)); r.torque_max = tau_max(k);
    res = [res, r]; %#ok<AGROW>
end

% ---- geometric SO(3) attitude law (for the SE(3) comparison controller) ----
% M = -kR e_R - kW e_W (+ gyroscopic and feed-forward terms). Linearized per axis it
% is a PD from attitude to torque: P on the attitude error, D on the low-passed gyro.
% Loop-shaped by hand: pidtune buys phase margin by pushing the PD zero (kR/kW) to
% ~0.3 rad/s, which leaves almost no attitude stiffness (errors decay over seconds).
% Instead the zero is pinned at wc/4 and kW sets the crossover.
geo_wc = [15, 15, 6];
geo_zero_ratio = 4;
geo = struct([]);
for k = 1:3
    G0 = tf(1, [1, P.drag_rot / Jd(k), 0]) * tf(1, [P.tau_m, 1]);   % alpha -> angle
    G0.InputDelay = Td_rate;
    z = geo_wc(k) / geo_zero_ratio;
    kd = 1 / abs(freqresp((z + s * F) * G0, geo_wc(k)));   % |L(j wc)| = 1
    Lg = kd * (z + s * F) * G0;                  % P on attitude, D on low-passed gyro
    g.name = names{k}; g.kR = Jd(k) * kd * z; g.kW = Jd(k) * kd; g.m = loop_metrics(Lg); g.L = Lg;
    geo = [geo, g]; %#ok<AGROW>
end

% ---- report + spec checks ----
fprintf('\n%-6s %8s %8s %8s %8s %8s | %8s %8s %8s %8s | %8s %8s %8s | %8s %8s\n', 'axis', 'Kp', 'Ki', ...
        'Kd', 'Tf', 'Kp_att', 'wc_r', 'PM_r', 'GM_r', 'Ms_r', 'wc_a', 'PM_a', 'GM_a', 'PM_rd', 'torque%');
for r = res
    fprintf('%-6s %8.3f %8.3f %8.4f %8.5f %8.3f | %8.1f %8.1f %8.1f %8.2f | %8.1f %8.1f %8.1f | %8.1f %8.0f\n', ...
            r.name, r.Kp, r.Ki, r.Kd, r.Tf, r.Kpa, r.rate.wc, r.rate.pm, r.rate.gm, r.rate.ms, ...
            r.att.wc, r.att.pm, r.att.gm, r.rate_d.pm, 100 * r.torque_peak / r.torque_max);
end
for r = res
    for m = {r.rate, r.rate_d, r.att}
        mm = m{1};
        assert(mm.pm >= spec.pm && mm.gm >= spec.gm && mm.ms <= spec.ms, ...
               '%s: PM %.1f GM %.1f Ms %.2f misses spec', r.name, mm.pm, mm.gm, mm.ms);
    end
    assert(r.torque_peak <= spec.torque_frac * r.torque_max, ...
           '%s: %d deg step needs %.3f N m, limit %.3f', r.name, step_deg, r.torque_peak, r.torque_max);
end
for g = geo
    fprintf('geometric %-6s kR %.4f N m/rad  kW %.4f N m s/rad | wc %.1f PM %.1f GM %.1f Ms %.2f\n', ...
            g.name, g.kR, g.kW, g.m.wc, g.m.pm, g.m.gm, g.m.ms);
    assert(g.m.pm >= spec.pm && g.m.gm >= spec.gm && g.m.ms <= spec.ms, ...
           'geometric %s: PM %.1f GM %.1f Ms %.2f misses spec', g.name, g.m.pm, g.m.gm, g.m.ms);
end
fprintf('All loops meet PM >= %d deg, GM >= %d dB, Ms <= %.1f; %d deg steps stay under %.0f%% torque.\n', ...
        spec.pm, spec.gm, spec.ms, step_deg, 100 * spec.torque_frac);

% ---- outputs ----
plot_bode(fullfile(outdir, 'rate_loop_bode.png'), {res(1).Lr, res(3).Lr}, ...
          {'roll/pitch', 'yaw'}, [res(1).rate, res(3).rate], 'Rate loop  L(s) = C(s) G(s) F(s) e^{-1.5 T_s s}');
plot_bode(fullfile(outdir, 'attitude_loop_bode.png'), {res(1).La, res(3).La}, ...
          {'roll/pitch', 'yaw'}, [res(1).att, res(3).att], 'Attitude loop (rate loop closed)');
plot_rate_steps(fullfile(outdir, 'rate_step.png'), res);
plot_att_steps(fullfile(outdir, 'attitude_step.png'), res, step_deg);
write_margins(fullfile(outdir, 'margins.md'), res, geo, spec, step_deg);
write_step_ref(fullfile(outdir, 'roll_step_ref.csv'), res(1));
write_header(fullfile(root, 'control', 'include', 'qr_ctrl_gains.h'), P, res, geo);
fprintf('Wrote plots, margins.md, roll_step_ref.csv and control/include/qr_ctrl_gains.h\n');
end

% =====================================================================
function tmax = available_torque(P)
% Max torque per axis with collective thrust held at hover (one pair up, the other down).
f_h = P.m * P.g / 4;
d = min(f_h, P.kf * P.w_max^2 - f_h);
a = P.arm / sqrt(2);
tmax = [4 * a * d; 4 * a * d; 4 * (P.km / P.kf) * d];
end

function m = loop_metrics(L)
[gm, pm, ~, wcp] = margin(L);
w = logspace(-1, log10(pi * 1000) - 0.01, 2000);
S = 1 ./ (1 + squeeze(freqresp(L, w)));
m = struct('gm', 20 * log10(gm), 'pm', pm, 'wc', wcp, 'ms', max(abs(S)));
end

function plot_bode(file, Ls, labels, metrics, ttl)
w = logspace(-0.5, log10(pi * 1000) - 0.01, 1500);
fig = figure('Visible', 'off', 'Position', [100, 100, 900, 650]);
light_theme(fig);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact');
a1 = nexttile(tl); a2 = nexttile(tl);
hold(a1, 'on'); hold(a2, 'on');
for i = 1:numel(Ls)
    [mag, ph] = bode(Ls{i}, w);
    mm = metrics(i);
    lbl = sprintf('%s: \\omega_c %.0f rad/s, PM %.0f°, GM %.1f dB, M_s %.2f', ...
                  labels{i}, mm.wc, mm.pm, mm.gm, mm.ms);
    semilogx(a1, w, 20 * log10(squeeze(mag)), 'LineWidth', 1.5, 'DisplayName', lbl);
    semilogx(a2, w, squeeze(ph), 'LineWidth', 1.5);
end
yline(a1, 0, 'k:', 'HandleVisibility', 'off');
yline(a2, -180, 'k:');
set([a1, a2], 'XScale', 'log', 'XLim', w([1, end]));
grid(a1, 'on'); grid(a2, 'on');
ylabel(a1, 'magnitude [dB]'); ylabel(a2, 'phase [deg]'); xlabel(a2, '\omega [rad/s]');
ylim(a1, [-60, 60]); ylim(a2, [-540, 0]);
legend(a1, 'Location', 'southwest');
title(tl, ttl);
exportgraphics(fig, file, 'Resolution', 110);
close(fig);
end

function plot_rate_steps(file, res)
fig = figure('Visible', 'off', 'Position', [100, 100, 800, 420]);
light_theme(fig);
ax = axes(fig); hold(ax, 'on'); grid(ax, 'on');
t = (0:1e-3:0.5)';
for k = [1, 3]
    y = step(res(k).Tr, t);
    si = stepinfo(y, t, 1);
    plot(ax, t, y, 'LineWidth', 1.5, 'DisplayName', sprintf('%s: rise %.0f ms, overshoot %.0f%%', ...
         res(k).name, 1e3 * si.RiseTime, si.Overshoot));
end
yline(ax, 1, 'k:', 'HandleVisibility', 'off');
xlabel(ax, 't [s]'); ylabel(ax, 'body rate [rad/s]');
title(ax, 'Rate loop: 1 rad/s step (D on measurement, gyro LPF, 1.5-sample delay)');
legend(ax, 'Location', 'southeast');
exportgraphics(fig, file, 'Resolution', 110);
close(fig);
end

function plot_att_steps(file, res, step_deg)
fig = figure('Visible', 'off', 'Position', [100, 100, 900, 650]);
light_theme(fig);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact');
for k = [1, 3]
    r = res(k);
    a = nexttile(tl); hold(a, 'on'); grid(a, 'on');
    plot(a, r.t, r.ang, 'LineWidth', 1.5);
    yline(a, step_deg, 'k:');
    title(a, {sprintf('%s %d° step', r.name, step_deg), sprintf('rise %.0f ms, overshoot %.1f%%, settle %.0f ms', ...
          1e3 * r.step.RiseTime, r.step.Overshoot, 1e3 * r.step.SettlingTime)}, 'FontWeight', 'normal');
    ylabel(a, 'angle [deg]');
end
for k = [1, 3]
    r = res(k);
    a = nexttile(tl); hold(a, 'on'); grid(a, 'on');
    plot(a, r.t, r.torque, 'LineWidth', 1.5);
    yline(a, r.torque_max, 'r--', 'available'); yline(a, -r.torque_max, 'r--');
    ylabel(a, 'torque [N m]'); xlabel(a, 't [s]');
    title(a, sprintf('peak %.3f N m (%.0f%% of available)', r.torque_peak, ...
          100 * r.torque_peak / r.torque_max), 'FontWeight', 'normal');
end
title(tl, 'Attitude step (linear cascade at hover)');
exportgraphics(fig, file, 'Resolution', 110);
close(fig);
end

function write_margins(file, res, geo, spec, step_deg)
fid = fopen(file, 'w');
c = onCleanup(@() fclose(fid));
fprintf(fid, '<!-- Generated by matlab/design_attitude.m. Do not edit by hand. -->\n');
fprintf(fid, '# Rate and attitude loop margins\n\n');
fprintf(fid, 'Specs: PM ≥ %d°, GM ≥ %d dB, M_s ≤ %.1f. A %d° step must stay under %.0f%% of the available torque.\n\n', ...
        spec.pm, spec.gm, spec.ms, step_deg, 100 * spec.torque_frac);
fprintf(fid, '## Gains\n\n| Axis | Kp | Ki | Kd | Tf [s] | Kp_att |\n|---|---|---|---|---|---|\n');
for r = res
    fprintf(fid, '| %s | %.4g | %.4g | %.4g | %.4g | %.4g |\n', r.name, r.Kp, r.Ki, r.Kd, r.Tf, r.Kpa);
end
fprintf(fid, '\nRate gains are normalized: the PID output is an angular acceleration [rad/s²], and torque = J × output.\n');
fprintf(fid, '\n## Margins\n\n| Loop | Axis | ω_c [rad/s] | PM [°] | GM [dB] | M_s |\n|---|---|---|---|---|---|\n');
loops = {'rate (continuous)', 'rate', 'rate (discrete, 1 kHz)', 'rate_d', 'attitude', 'att'};
for i = 1:2:numel(loops)
    for r = res
        m = r.(loops{i + 1});
        fprintf(fid, '| %s | %s | %.1f | %.1f | %.1f | %.2f |\n', loops{i}, r.name, m.wc, m.pm, m.gm, m.ms);
    end
end
fprintf(fid, '\n## Geometric SO(3) attitude law (comparison controller)\n\n');
fprintf(fid, 'The law is M = −k_R e_R − k_Ω e_Ω + feed-forward. Linearized per axis it is a PD controller, with the D term on the low-passed gyro.\n\n');
fprintf(fid, '| Axis | k_R [N m/rad] | k_Ω [N m s/rad] | ω_c [rad/s] | PM [°] | GM [dB] | M_s |\n|---|---|---|---|---|---|---|\n');
for g = geo
    fprintf(fid, '| %s | %.4g | %.4g | %.1f | %.1f | %.1f | %.2f |\n', g.name, g.kR, g.kW, g.m.wc, g.m.pm, g.m.gm, g.m.ms);
end
fprintf(fid, '\n## %d° attitude step\n\n| Axis | Rise [ms] | Overshoot [%%] | Settling 2%% [ms] | Peak torque [N m] | of available |\n|---|---|---|---|---|---|\n', step_deg);
for r = res
    fprintf(fid, '| %s | %.0f | %.1f | %.0f | %.3f | %.0f%% |\n', r.name, 1e3 * r.step.RiseTime, ...
            r.step.Overshoot, 1e3 * r.step.SettlingTime, r.torque_peak, 100 * r.torque_peak / r.torque_max);
end
end

function write_step_ref(file, r)
fid = fopen(file, 'w');
c = onCleanup(@() fclose(fid));
fprintf(fid, 't,roll_deg,wx,torque_x\n');
fprintf(fid, '%.4f,%.6f,%.6f,%.6f\n', [r.t, r.ang, r.w, r.torque].');
end

function write_header(file, P, res, geo)
fid = fopen(file, 'w');
c = onCleanup(@() fclose(fid));
f = @c_float;
fprintf(fid, '/* Generated by matlab/design_attitude.m. Do not edit by hand. */\n');
fprintf(fid, '#ifndef QR_CTRL_GAINS_H\n#define QR_CTRL_GAINS_H\n\n');
fprintf(fid, '/* Model the gains were designed for (sim/test/test_design_params.cpp checks these). */\n');
fprintf(fid, '#define QR_DESIGN_MASS %s\n', f(P.m));
fprintf(fid, '#define QR_DESIGN_JXX %s\n#define QR_DESIGN_JYY %s\n#define QR_DESIGN_JZZ %s\n', ...
        f(P.J(1, 1)), f(P.J(2, 2)), f(P.J(3, 3)));
fprintf(fid, '#define QR_DESIGN_ARM %s\n#define QR_DESIGN_KF %s\n#define QR_DESIGN_KM %s\n', ...
        f(P.arm), f(P.kf), f(P.km));
fprintf(fid, '#define QR_DESIGN_TAU_M %s\n#define QR_DESIGN_W_MAX %s\n#define QR_DESIGN_DRAG_ROT %s\n\n', ...
        f(P.tau_m), f(P.w_max), f(P.drag_rot));
fprintf(fid, '/* Loop timing */\n#define QR_RATE_LOOP_HZ %d\n#define QR_ATT_LOOP_HZ %d\n#define QR_GYRO_LPF_HZ %s\n\n', ...
        P.rate_hz, P.att_hz, f(P.gyro_lpf_hz));
fprintf(fid, '/* Rate PID per axis {roll, pitch, yaw}. Output is angular acceleration [rad/s^2];\n');
fprintf(fid, '   torque = J * output. D acts on the filtered measurement with filter time Tf. */\n');
fld = {'Kp', 'Ki', 'Kd', 'Tf'};
mac = {'QR_RATE_KP', 'QR_RATE_KI', 'QR_RATE_KD', 'QR_RATE_TF'};
for i = 1:4
    v = arrayfun(@(r) r.(fld{i}), res);
    fprintf(fid, '#define %s { %s, %s, %s }\n', mac{i}, f(v(1)), f(v(2)), f(v(3)));
end
v = arrayfun(@(r) r.Kpa, res);
fprintf(fid, '\n/* Attitude P per axis: body-rate setpoint [rad/s] per rad of attitude error. */\n');
fprintf(fid, '#define QR_ATT_KP { %s, %s, %s }\n\n', f(v(1)), f(v(2)), f(v(3)));
kr = arrayfun(@(g) g.kR, geo); kw = arrayfun(@(g) g.kW, geo);
fprintf(fid, '/* Geometric SO(3) attitude law: M = -kR e_R - kW e_W + ... [N m/rad], [N m s/rad]. */\n');
fprintf(fid, '#define QR_GEOM_KR { %s, %s, %s }\n', f(kr(1)), f(kr(2)), f(kr(3)));
fprintf(fid, '#define QR_GEOM_KW { %s, %s, %s }\n\n#endif /* QR_CTRL_GAINS_H */\n', f(kw(1)), f(kw(2)), f(kw(3)));
end

function light_theme(fig)
% Docs plots use a light background regardless of the desktop theme.
try
    theme(fig, 'light');
catch
    set(fig, 'Color', 'w');
end
end

function str = c_float(x)
% C float literal: '1' -> '1.0f', '6.8e-06' -> '6.8e-06f'.
str = sprintf('%.9g', x);
if ~any(str == '.' | str == 'e'), str = [str '.0']; end
str = [str 'f'];
end
