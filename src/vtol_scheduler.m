function alpha = vtol_scheduler(t, t_start, t_end)
% VTOL_SCHEDULER Smooth cosine tilt-rotor angle schedule (0 = hover, pi/2 = cruise).
    if t <= t_start
        alpha = 0.0;
    elseif t >= t_end
        alpha = pi / 2;
    else
        s = (t - t_start) / (t_end - t_start);
        alpha = (pi / 2) * 0.5 * (1 - cos(pi * s));
    end
end
