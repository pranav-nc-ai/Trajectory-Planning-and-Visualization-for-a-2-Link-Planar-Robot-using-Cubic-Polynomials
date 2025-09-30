clc; clear; close all;
%Robot Parameters and Target Definition
L1 = 1.0; % Length of Link 1 (units)
L2 = 0.5; % Length of Link 2 (units)
% Define Start and End Points for the End-Effector (X, Y)
P_start = [1.5; 0];    % Start position: [1.5, 0]
P_end   = [0.5; 0.5];  % End position: [0.5, 0.5]
T_time  = 4;           % Total trajectory time (seconds)
N_steps = 100;         % Number of steps for smooth simulation
t       = linspace(0, T_time, N_steps); % Time vector
fprintf('--- 2-Link Planar Robot Trajectory Planning ---\n');
fprintf('Target Start Position: (%.2f, %.2f)\n', P_start(1), P_start(2));
fprintf('Target End Position: (%.2f, %.2f)\n', P_end(1), P_end(2));
%Inverse Kinematics (IK) to find Start and End Joint Angles (Rad)
% Start Angles (qs)
[qs1, qs2] = inverse_kinematics(P_start(1), P_start(2), L1, L2);
qs = [qs1; qs2];
% End Angles (qf)
[qf1, qf2] = inverse_kinematics(P_end(1), P_end(2), L1, L2);
qf = [qf1; qf2];
fprintf('\nIK Results:\n');
fprintf('Start Angles (q_s): q1 = %.2f deg, q2 = %.2f deg\n', rad2deg(qs(1)), rad2deg(qs(2)));
fprintf('End Angles (q_f): q1 = %.2f deg, q2 = %.2f deg\n', rad2deg(qf(1)), rad2deg(qf(2)));
q_traj = zeros(N_steps, 2); % To store [theta1, theta2] for all time steps
for i = 1:2 % Iterate for joint 1 and joint 2
    q_s = qs(i);
    q_f = qf(i);
    T   = T_time;
% Cubic polynomial coefficients (assuming zero initial/final velocity)
    a0 = q_s;
    a1 = 0;
    a2 = (3 * (q_f - q_s)) / (T^2);
    a3 = (-2 * (q_f - q_s)) / (T^3);
% Generate trajectory points q(t)
    q_traj(:, i) = a0 + a1 * t' + a2 * t'.^2 + a3 * t'.^3;
end
%Plot 1: Joint Angle Trajectories vs. Time
figure;
plot(t, rad2deg(q_traj(:, 1)), 'r-', 'LineWidth', 2); hold on;
plot(t, rad2deg(q_traj(:, 2)), 'b--', 'LineWidth', 2);
title('Plot 1: Joint Angle Trajectories (Cubic Polynomial)');
xlabel('Time (s)');
ylabel('Joint Angle (Degrees)');
legend('Joint 1 (\theta_1)', 'Joint 2 (\theta_2)', 'Location', 'best');
grid on;
%Forward Kinematics (FK) and Animation
figure;
hold on;
axis equal;
grid on;
title('Plot 2: 2-Link Planar Robot Trajectory Visualization');
xlabel('X Position (m)');
ylabel('Y Position (m)');
xlim([-L1-L2, L1+L2]); ylim([-L1-L2, L1+L2]); % Set dynamic axis limits
h_line = plot(NaN, NaN, 'k-o', 'LineWidth', 3, 'MarkerSize', 8, 'MarkerFaceColor', 'g');
h_trace = plot(NaN, NaN, 'r:', 'LineWidth', 1); % Trace of end-effector
EndEffector_X = zeros(N_steps, 1);
EndEffector_Y = zeros(N_steps, 1);
for k = 1:N_steps
    theta1 = q_traj(k, 1);
    theta2 = q_traj(k, 2);
    % FK Calculation
    x1 = L1 * cos(theta1);
    y1 = L1 * sin(theta1);
    x2 = x1 + L2 * cos(theta1 + theta2);
    y2 = y1 + L2 * sin(theta1 + theta2);
    EndEffector_X(k) = x2;
    EndEffector_Y(k) = y2;
    % Update the plot data for the robot arm
    set(h_line, 'XData', [0 x1 x2], 'YData', [0 y1 y2]);
    % Update the end-effector trace
    set(h_trace, 'XData', EndEffector_X(1:k), 'YData', EndEffector_Y(1:k));
    drawnow;
    pause(0.01);
end
legend('Robot Arm', 'End-Effector Path');
function [theta1, theta2] = inverse_kinematics(xg, yg, L1, L2)
    % Calculate D using Law of Cosines
    D = (xg^2 + yg^2 - L1^2 - L2^2) / (2 * L1 * L2);
    if abs(D) > 1
        warning('Target outside workspace. Returning zero angles.');
        theta1 = 0; theta2 = 0;
        return;
    end
    % Elbow-Down Solution for theta2
    % theta2 = atan2(sqrt(1 - D^2), D); % Based on Lab 5 formula [cite: 467]
    theta2 = -atan2(sqrt(1 - D^2), D); % Use negative for Elbow-Down  
    % theta1 calculation
    alpha = atan2(yg, xg);
    beta = atan2(L2 * sin(theta2), L1 + L2 * cos(theta2));
    theta1 = alpha - beta;    
    % Normalize to [-pi, pi]
    theta1 = mod(theta1 + pi, 2*pi) - pi;
    theta2 = mod(theta2 + pi, 2*pi) - pi;
end