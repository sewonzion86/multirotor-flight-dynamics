clear; clc; close all;

m     = 0.5;
Kp    = 4.5;
Kd    = 1.8;
x_cmd = 2.0;
t_step = 1.0;
t_end  = 6.0;

odefun = @(t, y) drone_dynamics(t, y, m, Kp, Kd, x_cmd, t_step);

tspan = linspace(0, t_end, 300);
y0 = [0; 0];

[t, y] = ode45(odefun, tspan, y0);
altitude = y(:,1);

fig = figure('Color','w','Position',[100 100 900 450]);

ax1 = subplot(1,2,1);
hold(ax1,'on'); grid(ax1,'on');
xlim(ax1, [-1 1]); ylim(ax1, [-0.3 3]);
xlabel(ax1,''); ylabel(ax1,'Altitude (m)');
title(ax1,'Drone climb');
yline(ax1, 0, 'k-', 'LineWidth', 2);
yline(ax1, x_cmd, 'r--', 'Target altitude');

droneBody = rectangle(ax1, 'Position',[-0.25 0-0.05 0.5 0.1], ...
    'Curvature',0.3, 'FaceColor',[0.2 0.5 0.9], 'EdgeColor','k');
armL = plot(ax1, [-0.25 -0.5], [0 0.15], 'k-', 'LineWidth', 2);
armR = plot(ax1, [0.25 0.5], [0 0.15], 'k-', 'LineWidth', 2);
rotL = plot(ax1, -0.5, 0.15, 'o', 'MarkerSize', 10, 'MarkerFaceColor',[1 0.6 0.1]);
rotR = plot(ax1, 0.5, 0.15, 'o', 'MarkerSize', 10, 'MarkerFaceColor',[1 0.6 0.1]);

ax2 = subplot(1,2,2);
hold(ax2,'on'); grid(ax2,'on');
xlim(ax2, [0 t_end]); ylim(ax2, [-0.3 3]);
xlabel(ax2,'Time (s)'); ylabel(ax2,'Altitude (m)');
title(ax2,'Scope trace (live)');
yline(ax2, x_cmd, 'r--');
liveLine = animatedline(ax2, 'Color',[0.2 0.5 0.9], 'LineWidth', 2);

for k = 1:length(t)
    h = altitude(k);

    droneBody.Position(2) = h - 0.05;
    armL.YData = [h h+0.15];
    armR.YData = [h h+0.15];
    rotL.YData = h + 0.15;
    rotR.YData = h + 0.15;

    addpoints(liveLine, t(k), h);

    drawnow;
    pause(0.01);
end

function dydt = drone_dynamics(t, y, m, Kp, Kd, x_cmd, t_step)
    x    = y(1);
    xdot = y(2);

    cmd = x_cmd * (t >= t_step);

    thrust_accel = (Kp*(cmd - x) - Kd*xdot) / m;
    dydt = [xdot; thrust_accel];
end
