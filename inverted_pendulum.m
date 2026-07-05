clear;
clc;
close all;
%% Parameters
M = 0.5;      % Cart mass (kg)
m = 0.2;      % Pendulum mass (kg)
l = 0.3;      % Distance from pivot to COM (m)
g = 9.81;     % Gravity (m/s^2)
%% Initial Conditions
x = 0;
x_dot = 0;
theta = deg2rad(190);
theta_dot = 0;
%% Simulation Settings
dt = 0.001;
T = 10;
time = 0:dt:T;
%% Memory Allocation
x_history = zeros(size(time));
xdot_history = zeros(size(time));
theta_history = zeros(size(time));
thetadot_history = zeros(size(time));
% Store initial conditions
x_history(1) = x;
xdot_history(1) = x_dot;
theta_history(1) = theta;
thetadot_history(1) = theta_dot;
%% Simulation Loop
eintegral = 0;
previous_error = 0;
for i = 2:length(time)
    %% PID Controller
% Reference angle (upright)
    theta_ref = pi;
    error = theta - theta_ref;
    Kp = 50;
    Ki = 8;
    Kd = 20;
    eintegral = eintegral + error*dt;
    ederivative = (error - previous_error)/dt;
% control force
    F = (Kp*error + Ki*eintegral + Kd*ederivative);
% Save error for next iteration
    previous_error = error;
% Coefficient matrix
    A = [M+m,             -m*l*cos(theta);
         -cos(theta),      l];
% Right-hand side vector
    B = [F - m*l*theta_dot^2*sin(theta);
         -g*sin(theta)];
% Solve for accelerations
    accelerations = A \ B;
    x_ddot = accelerations(1);
    theta_ddot = accelerations(2);
% Euler Integration
    x_dot = x_dot + x_ddot*dt;
    x = x + x_dot*dt;
    theta_dot = theta_dot + theta_ddot*dt;
    theta = theta + theta_dot*dt;
% Store results
    x_history(i) = x;
    xdot_history(i) = x_dot;
    theta_history(i) = theta;
    thetadot_history(i) = theta_dot;
end
%% Plot Cart Position
figure;
plot(time, x_history, 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Cart Position (m)');
title('Cart Position');
grid on;
%% Plot Pendulum Angle
figure;
plot(time, rad2deg(unwrap(theta_history)), 'LineWidth', 2);
xlabel('Time (s)');
ylabel('Angle (degrees)');
title('Inverted Pendulum Angle');
grid on;
%% Animation
figure;
axis equal;
grid on;
hold on;
xlim([-1 1]);
ylim([-0.5 0.8]);
cartWidth = 0.2;
cartHeight = 0.1;
for i = 1:10:length(time)
    cla
% Cart
    rectangle('Position',...
        [x_history(i)-cartWidth/2, -cartHeight/2,...
         cartWidth, cartHeight],...
'FaceColor',[0.2 0.6 1]);
% Pendulum end point
    xp = x_history(i) - l*sin(theta_history(i));
    yp = cartHeight/2 - l*cos(theta_history(i));
% Pendulum rod
    plot([x_history(i) xp],...
         [cartHeight/2 yp],...
'LineWidth',3);
% Pendulum mass
    plot(xp, yp,'o',...
'MarkerSize',12,...
'MarkerFaceColor','r');
    drawnow;
end