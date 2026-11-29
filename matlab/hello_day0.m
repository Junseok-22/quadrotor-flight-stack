%% Day 0 MATLAB check: Control System Toolbox + Simulink present.
% Run from the repo's matlab/ folder on Windows, e.g.
%   cd('\\wsl.localhost\Ubuntu\home\<you>\quadrotor\matlab'); hello_day0
v = ver;
names = {v.Name};
need = {'Control System Toolbox', 'Simulink'};
for k = 1:numel(need)
    assert(any(strcmp(names, need{k})), 'Missing toolbox: %s', need{k});
end

% Toy roll axis: double integrator with motor lag, PD controller.
s = tf('s');
G = 1 / (s^2 * (0.02*s + 1));
C = 8 * (1 + 0.25*s);
L = C * G;
[Gm, Pm] = margin(L);
fprintf('hello matlab: GM = %.1f dB, PM = %.1f deg\n', 20*log10(Gm), Pm);

figure; step(feedback(L, 1)); grid on; title('Day 0 toy roll step');
if ~exist('../docs', 'dir'), mkdir('../docs'); end
saveas(gcf, '../docs/day0_matlab_step.png');

load_system('simulink');  % confirms Simulink license checks out
disp('Simulink OK');
