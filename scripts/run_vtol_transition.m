%% Tilt-Rotor VTOL Hover-to-Cruise Transition Simulation
clear; clc; close all;

rootDir = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(rootDir, 'src'));

p.m = 2.2; p.g = 9.81; p.rho = 1.225; p.S = 0.32; p.CL = 0.65; p.CD = 0.06;
dt = 0.01; t = 0:dt:15.0; N = numel(t);

x = [0.0; 15.0; 0.0]; % [V; z; vz]
X_h = zeros(3, N);
A_h = zeros(1, N);

for k = 1:N
    tk = t(k);
    alpha = vtol_scheduler(tk, 3.0, 9.0);
    Lift_est = 0.5 * p.rho * x(1)^2 * p.S * p.CL;

    % Altitude hold + forward speed regulation
    az_cmd = 3.0 * (15.0 - x(2)) - 2.5 * x(3);
    T_vert = max(p.m * (p.g + az_cmd) - Lift_est, 0.5);
    T_fwd  = 2.0 * (12.0 - x(1)) * sin(alpha);
    T = min(max(T_vert / max(cos(alpha), 0.25) + T_fwd, 0.0), 45.0);

    X_h(:, k) = x;
    A_h(k)    = rad2deg(alpha);
    x = x + dt * vtol_transition_dynamics(x, T, alpha, p);
end

figure('Name', 'VTOL Transition Corridor', 'Color', 'w');
subplot(3,1,1); plot(t, X_h(1,:), 'b-', 'LineWidth', 1.5); grid on; ylabel('Airspeed (m/s)');
title('Tilt-Rotor VTOL Hover-to-Cruise Transition');
subplot(3,1,2); plot(t, X_h(2,:), 'g-', 'LineWidth', 1.5); grid on; ylabel('Altitude (m)');
subplot(3,1,3); plot(t, A_h, 'r-', 'LineWidth', 1.5); grid on; ylabel('Tilt Angle (deg)'); xlabel('Time (s)');
