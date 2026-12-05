%MAGLEV_DESIGN  Maglev: observer-based LQR with integral action, designed and
%   tested on the nonlinear plant. Plain MATLAB + Control System Toolbox
%   (lqr, c2d, dlqr). Also runs in GNU Octave with `pkg load control`.
%
%   Plant: a 20 mm steel ball under a hand-wound coil on an M8 steel core.
%     m*x'' = m*g - C*(i/x)^2              x = gap (m), down is positive
%     L*i'  = V - R*i                      V = PWM duty * Vs (0..Vs, one-direction MOSFET)
%   Sensor: SS49E Hall under the coil. It sees the ball AND the coil's own field:
%     y = y0 + a_x*(x - x0) + a_i*(i - i0)      (identified on the bench, see README)
%   A plain PID that reads y as "position" is fooled by the coil term a_i*i. The
%   Luenberger observer uses the full C = [a_x 0 a_i] and recovers the true gap.
clear; close all; clc;
if exist('OCTAVE_VERSION','builtin'), pkg load control; end
here = fileparts(mfilename('fullpath'));  docs = fullfile(here,'..','docs');  fw = fullfile(here,'..','firmware','Maglev_Controller');
if ~exist(docs,'dir'), mkdir(docs); end;  if ~exist(fw,'dir'), mkdir(fw); end

% ---------------- parameters (replace with bench-identified values) -----------
p.m  = 0.033;      % steel ball 20 mm (kg)
p.g  = 9.81;
p.R  = 4.0;        % coil resistance (ohm), 0.5 mm wire ~ 800 turns
p.L  = 0.030;      % coil inductance (H) near the operating gap
p.Vs = 12;         % PWM supply (V)
p.x0 = 0.010;      % operating gap 10 mm
p.i0 = 0.80;       % hold current at x0 (A), measured on the bench
p.C  = p.m*p.g*p.x0^2/p.i0^2;          % force constant from the hold point (overwritten by plant_params.m)
p.ax = -120;       % Hall sensitivity to gap (V/m)   (ball closer -> more field)
p.ai = 0.35;       % Hall sensitivity to coil current (V/A)
p.Ts = 0.5e-3;     % control period 2 kHz on the ESP32
if exist(fullfile(here,'plant_params.m'),'file')          % bench-identified values
    run(fullfile(here,'plant_params.m'));  p.g = 9.81;
    fprintf('Using bench-identified plant (sim/plant_params.m)\n');
else
    fprintf('Using PLACEHOLDER plant numbers - run identify_plant.m after the bench tests\n');
end
V0 = p.R*p.i0;

% ---------------- linearisation about (x0, 0, i0) ------------------------------
kx = 2*p.C*p.i0^2/(p.m*p.x0^3);        % d(x'')/dx   (> 0: open-loop unstable)
ki = -2*p.C*p.i0/(p.m*p.x0^2);         % d(x'')/di
A = [0 1 0; kx 0 ki; 0 0 -p.R/p.L];
B = [0; 0; 1/p.L];
Cm = [p.ax 0 p.ai];
fprintf('Open-loop poles: %s  (one in the right half-plane -> unstable)\n', mat2str(eig(A).',4));

% ---------------- discrete LQR with integral of gap error ----------------------
sysd = c2d(ss(A,B,Cm,0), p.Ts, 'zoh');  Ad = sysd.A;  Bd = sysd.B;
Aa = [Ad zeros(3,1); [1 0 0]*p.Ts 1];  Ba = [Bd; 0];       % 4th state: integral of x error
Q  = diag([1/(0.5e-3)^2, 1/(0.05)^2, 1/(0.5)^2, 1/(0.2e-3*0.1)^2]);
Rw = 1/(3)^2;                                               % ~3 V of control effort
K  = dlqr(Aa, Ba, Q, Rw);
% ---------------- discrete observer (dual LQR = steady-state Kalman) ------------
Lo = dlqr(Ad.', Cm.', diag([1e-6 1e-2 1e-2]), 1e-4).';
fprintf('Controller poles |z|: %s\nObserver  poles |z|: %s\n', ...
  mat2str(abs(eig(Aa-Ba*K)).',3), mat2str(abs(eig(Ad-Lo*Cm)).',3));

% ---------------- nonlinear simulation ----------------------------------------
T = 2.0;  N = round(T/p.Ts);  sub = 10;  h = p.Ts/sub;
f = @(s,V) [s(2); p.g - p.C*(s(3)/s(1))^2/p.m; (V - p.R*s(3))/p.L];
runs = {'observer','raw sensor'};  res = struct();
for r = 1:2
    s = [p.x0+1e-3; 0; p.i0];  xh = zeros(3,1);  zi = 0;  V = V0;
    X = zeros(4,N);
    for k = 1:N
        t = k*p.Ts;
        xref = p.x0 - 2e-3*(t > 1.0);                         % 2 mm step up at t = 1 s
        y = p.ax*(s(1)-p.x0) + p.ai*(s(3)-p.i0) + 2e-3*randn;  % Hall reading (2 mV noise)
        if r == 1
            xh = Ad*xh + Bd*(V - V0) + Lo*(y - Cm*Ad*xh - Cm*Bd*(V - V0));  % predictor-corrector
            dx = xh;
        else
            dx = [y/p.ax; 0; s(3)-p.i0];                       % "PID-style": treat y as gap
            if k > 1, dx(2) = (dx(1) - X(4,k-1))/p.Ts; end
        end
        zi = zi + (dx(1) - (xref - p.x0))*p.Ts;
        V = V0 - K*[dx - [xref-p.x0;0;0]; zi];
        V = min(max(V, 0), p.Vs);                              % one-direction PWM
        Fd = 0.15*(t > 0.5 && t < 0.52);                        % 150 mN tap for 20 ms
        for j = 1:sub                                           % RK4
            k1 = f(s,V); k2 = f(s+h/2*k1,V); k3 = f(s+h/2*k2,V); k4 = f(s+h*k3,V);
            s = s + h/6*(k1+2*k2+2*k3+k4);  s(2) = s(2) + Fd/p.m*h;
        end
        s(1) = min(max(s(1), 1e-3), 0.03);                      % ball hits coil / falls
        X(:,k) = [s; dx(1)];
    end
    res(r).t = (1:N)*p.Ts;  res(r).x = X(1,:);  res(r).i = X(3,:);
    ok = all(res(r).x > 1.5e-3 & res(r).x < 0.029);
    e = res(r).x(res(r).t > 1.5) - (p.x0 - 2e-3);
    fprintf('%-11s stable: %d   gap RMS error after step: %.3f mm\n', runs{r}, ok, 1e3*sqrt(mean(e.^2)));
end

fig = figure('Position',[50 50 900 600]);
subplot(2,1,1); plot(res(1).t, 1e3*res(1).x, 'b', res(2).t, 1e3*res(2).x, 'r'); grid on;
ylabel('gap (mm)'); legend('observer + LQR', 'raw Hall as position'); ylim([0 30]);
title('Maglev: observer removes the coil''s own field from the Hall reading');
subplot(2,1,2); plot(res(1).t, res(1).i, 'b'); grid on; xlabel('t (s)'); ylabel('coil current (A)');
title('Tap at 0.5 s, 2 mm step up at 1.0 s');
print(fig, fullfile(docs,'maglev_response.png'), '-dpng', '-r150');

% ---------------- export gains for the ESP32 -----------------------------------
fid = fopen(fullfile(fw,'maglev_gains.h'),'w');
fprintf(fid,'// Generated by sim/maglev_design.m  (Ts = %.6f s)\n#pragma once\n', p.Ts);
fprintf(fid,'const float TS = %.8ff, X0 = %.6ff, I0 = %.4ff, V0 = %.4ff, VS = %.2ff;\n', p.Ts, p.x0, p.i0, V0, p.Vs);
fprintf(fid,'const float AX = %.6ff, AI = %.6ff;\n', p.ax, p.ai);
w = @(name,M) fprintf(fid,'const float %s[%d] = {%s};\n', name, numel(M), strjoin(arrayfun(@(v) sprintf('%.8ef',v), M.', 'UniformOutput',false), ', '));
w('AD', Ad); w('BD', Bd); w('LO', Lo); w('KLQR', K);
fclose(fid);
fprintf('Saved docs/maglev_response.png and firmware/maglev_gains.h\n');
