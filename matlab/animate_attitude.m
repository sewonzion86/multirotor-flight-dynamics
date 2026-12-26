clear; clc; close all;

m  = 0.5;
Iy = 0.02;

Kp_z = 4.5;  Kd_z = 1.8;
Kp_r = 2.0;  Kd_r = 0.4;
Kp_p = 2.0;  Kd_p = 0.4;

z_cmd    = 2.0;   t_z    = 1.0;
roll_cmd = 0.3;   t_roll = 3.0;
pitch_cmd= 0.2;   t_pitch= 5.0;

t_end = 8.0;

odefun = @(t,y) quad_dynamics(t, y, m, Iy, Kp_z,Kd_z,z_cmd,t_z, ...
                                        Kp_r,Kd_r,roll_cmd,t_roll, ...
                                        Kp_p,Kd_p,pitch_cmd,t_pitch);

tspan = linspace(0, t_end, 400);
y0 = zeros(6,1);
[t, Y] = ode45(odefun, tspan, y0);

z     = Y(:,1);
phi   = Y(:,3);
theta = Y(:,5);

armPts = [ 0.3  0.3  0;
          -0.3  0.3  0;
          -0.3 -0.3  0;
           0.3 -0.3  0]';
center = [0;0;0];

fig = figure('Color','w','Position',[100 100 750 700]);
ax = axes(fig); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
xlim(ax,[-1.5 1.5]); ylim(ax,[-1.5 1.5]); zlim(ax,[-0.3 3]);
xlabel(ax,'x'); ylabel(ax,'y'); zlabel(ax,'altitude (m)');
title(ax,'Quadcopter: altitude + roll + pitch (3D)');
view(ax, 45, 25);
[gx,gy] = meshgrid(-1.5:0.5:1.5, -1.5:0.5:1.5);
surf(ax, gx, gy, zeros(size(gx)), 'FaceAlpha',0.05, 'EdgeColor',[0.8 0.8 0.8]);

armLines = gobjects(4,1);
for k = 1:4
    armLines(k) = plot3(ax,[0 0],[0 0],[0 0],'k-','LineWidth',3);
end
rotorDots = plot3(ax, zeros(1,4), zeros(1,4), zeros(1,4), 'o', ...
    'MarkerSize',14,'MarkerFaceColor',[1 0.6 0.1],'MarkerEdgeColor','k');
bodyDot = plot3(ax, 0,0,0,'o','MarkerSize',12,'MarkerFaceColor',[0.2 0.5 0.9]);
txt = text(ax,-1.4,-1.4,2.8,'','FontSize',10,'FontName','Consolas');

for k = 1:length(t)
    R = rotY(theta(k)) * rotX(phi(k));

    worldArms = R*armPts + [0;0;z(k)];
    worldCenter = R*center + [0;0;z(k)];

    for a = 1:4
        set(armLines(a), 'XData', [worldCenter(1) worldArms(1,a)], ...
                          'YData', [worldCenter(2) worldArms(2,a)], ...
                          'ZData', [worldCenter(3) worldArms(3,a)]);
    end
    set(rotorDots, 'XData', worldArms(1,:), 'YData', worldArms(2,:), 'ZData', worldArms(3,:));
    set(bodyDot, 'XData', worldCenter(1), 'YData', worldCenter(2), 'ZData', worldCenter(3));

    set(txt, 'String', sprintf('t=%.2fs  z=%.2fm  roll=%.1f°  pitch=%.1f°', ...
        t(k), z(k), rad2deg(phi(k)), rad2deg(theta(k))));

    drawnow;
    pause(0.015);
end

function R = rotX(a)
    R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = rotY(a)
    R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end

function dydt = quad_dynamics(t, y, m, Iy, ...
        Kp_z,Kd_z,z_cmd,t_z, Kp_r,Kd_r,roll_cmd,t_roll, Kp_p,Kd_p,pitch_cmd,t_pitch)

    z=y(1); zdot=y(2); phi=y(3); phidot=y(4); theta=y(5); thetadot=y(6);

    zc     = z_cmd     * (t >= t_z);
    rollc  = roll_cmd  * (t >= t_roll);
    pitchc = pitch_cmd * (t >= t_pitch);

    zddot     = (Kp_z*(zc - z)         - Kd_z*zdot)     / m;
    phiddot   = (Kp_r*(rollc - phi)    - Kd_r*phidot)   / Iy;
    thetaddot = (Kp_p*(pitchc - theta) - Kd_p*thetadot) / Iy;

    dydt = [zdot; zddot; phidot; phiddot; thetadot; thetaddot];
end
