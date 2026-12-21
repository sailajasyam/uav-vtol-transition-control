function x_dot = vtol_transition_dynamics(x, T, alpha, p)
% VTOL_TRANSITION_DYNAMICS Longitudinal VTOL dynamics [V; z; vz].
    V = max(x(1), 0.0);
    vz = x(3);

    Lift = 0.5 * p.rho * V^2 * p.S * p.CL;
    Drag = 0.5 * p.rho * V^2 * p.S * p.CD;

    V_dot  = (T * sin(alpha) - Drag) / p.m;
    z_dot  = vz;
    vz_dot = (T * cos(alpha) + Lift) / p.m - p.g;

    x_dot = [V_dot; z_dot; vz_dot];
end
