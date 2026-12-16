clc;
clear;
close all;


%% *** Robot (kinematic) model parameters *** 
l0 = 81.0; % in cm
l1 = 20.0; 
l2 = 60.0;
l4 = 14.0;
l5 = 55.0;
l7 = 10.0;

% *** sampling period *** 
% *** for the robot motion, kinematic simulation: 
dt = 0.001; %dt = 0.001; i.e. 1 msec)  

%initial/final end-point position --> desired task-space trajectory
h = 85; % za = zb = h = 50cm (free to change)

%initial end-point position
xa = 50; % in cm
ya = -5;
za = h;

%final end-point position
xb = 70;
yb = 5;
zb = h;


%% ***Trajectory Design*** 
ksi_final1 = 0.25;
ksi_final2 = 0.75;
ksi_final3 = 1.0;

tf1 = 1.25;
tf2 = 3.75;
tf3 = 5.0;
tf4 = 6.25;
tf5 = 8.75;
tf6 = 10;

ksi_der_final1 = (ksi_final2 - ksi_final1)/(tf3-2*tf1);

t1 = 0:dt:tf1;
t2 = tf1+dt:dt:tf2;
t3 = tf2+dt:dt:tf3;
t4 = tf3+dt:dt:tf4;
t5 = tf4+dt:dt:tf5;
t6 = tf5+dt:dt:tf6;

% phase 1 - interpolation function 1
a0 = 0;
a1 = 0;
a2 = (3/tf1.^2)*ksi_final1 - (1/tf1)*ksi_der_final1;
a3 = (-2/tf1^3)*ksi_final1 + (1/tf1^2)*ksi_der_final1;

phase1 = a0 + a1*t1 + a2*t1.^2 + a3*t1.^3;  

% phase 2 - interpolation function 2
phase2 = ksi_final1 + ksi_der_final1*(t2-tf1);

% phase 3 - interpolation function 3
b0 = 9;
b1 = -32/5;
b2 = 8/5;
b3 = -16/125;

phase3 = b0 + b1*(t3) + b2*(t3).^2 + b3*(t3).^3;

% phase 4 - interpolation function 4
c0 = -23;
c1 = 64/5;
c2 = -56/25;
c3 = 16/125;

phase4 = c0 + c1*t4 + c2*(t4.^2) + c3*(t4.^3);

% phase 5 - interpolation function 5
phase5 = ksi_final2 - ksi_der_final1*(t5-tf4);

% phase 6 - interpolation function 6
d0 = -96;
d1 = 32;
d2 = -88/25;
d3 = 16/125;

phase6 = d0 + d1*t6 + d2*(t6.^2) + d3*(t6.^3);

% ksi plot
ksi = [phase1 phase2 phase3 phase4 phase5 phase6];
t = 0:dt:10;
figure;
subplot(2, 1, 1);
plot(t, ksi, 'LineWidth', 2, Color='r');
title('Interpolation Polynomial $\xi(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$\xi$','Interpreter','latex');
grid on;

ksi_der = diff(ksi);
ksi_der = [ksi_der 0];
subplot(2, 1, 2);
plot(t, ksi_der, LineWidth=2);
title('Interpolation Speed $\dot{\xi}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$\dot{\xi}$','Interpreter','latex');
grid on;

% trajectory plots
trax = xa + ksi.*(xb-xa);
tray = ya + ksi.*(yb-ya);
traz = za + ksi.*(zb-za);

figure;
subplot(3, 1, 1);
plot(t, trax, 'LineWidth', 2, Color='b');
title('Desired Position $p_{E_{x}}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$p_{E_{x}}$','Interpreter','latex');
grid on;
subplot(3, 1, 2);
plot(t, tray, 'LineWidth', 2, Color='g');
title('Desired Position $p_{E_{y}}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$p_{E_{y}}$','Interpreter','latex');
grid on;
subplot(3, 1, 3);
plot(t, traz, 'LineWidth', 2, Color='r');
title('Desired Position $p_{E_{z}}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$p_{E_{z}}$','Interpreter','latex');
grid on;

ux = diff(trax);
uy = diff(tray);
uz = diff(traz);

figure;
subplot(3, 1, 1);
plot(t(1:end-1), ux, 'LineWidth', 2, Color='b');
title('Desired Velocity $u_{E_{x}}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$u_{E_{x}}$','Interpreter','latex');
grid on;
subplot(3, 1, 2);
plot(t(1:end-1), uy, 'LineWidth', 2, Color='g');
title('Desired Velocity $u_{E_{y}}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$u_{E_{y}}$','Interpreter','latex');
grid on;
subplot(3, 1, 3);
plot(t(1:end-1), uz, 'LineWidth', 2, Color='r');
title('Desired Velocity $u_{E_{z}}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$u_{E_{z}}$','Interpreter','latex');
grid on;

 
%% *** Inverse Kinematics *** 

% Joint 1
q1 = atan2(tray, trax); % elbow down configuration
% or q1 = atan2(-tray, -trax);

% Joint 3
d = sqrt((l5+l7)^2+l4^2);
c3 = ((traz-l0).^2 +((tray./sin(q1))-l1).^2-l2^2-d^2)/(2*l2*d);
s3 = sqrt(1-c3);
q3 = atan2(s3, c3) - atan2(l5+l7, l4);

% Joint 2
q2 = atan2((tray./sin(q1))-l1, traz-l0) - atan2(d*s3, l2+ d*c3);


%% *** Forward Kinematics *** 

% Joint 1
x1 = l1*cos(q1);
y1 = l1*sin(q1);
z1 = l0*ones(1, length(x1));

% Joint 2
x2 = l2*cos(q1).*sin(q2) + l1*cos(q1);
y2 = l2*sin(q1).*sin(q2) + l1*sin(q1);
z2 = l2*cos(q2) + l0;

% Joint 3
x3 = l4*cos(q1).*sin(q2+q3) + l2*cos(q1).*sin(q2) + l1*cos(q1);
y3 = l4*sin(q1).*sin(q2+q3) + l2*sin(q1).*sin(q2) + l1*sin(q1);
z3 = l4*cos(q2+q3) + l2*cos(q2) + l0;


%% *** Joint Space Visualization ***

% Joint Variables
figure;
subplot(3, 1, 1);
plot(t, q1, 'LineWidth', 2, Color='b');
title('Joint Variable $q_{1}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$q_{1}$','Interpreter','latex');
grid on;

subplot(3, 1, 2);
plot(t, q2, 'LineWidth', 2, Color='g');
title('Joint Variable $q_{2}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$q_{2}$','Interpreter','latex');
grid on;

subplot(3, 1, 3);
plot(t, q3, 'LineWidth', 2, Color='r');
title('Joint Variable $q_{3}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$q_{3}$','Interpreter','latex');
grid on;

% Joint Velocities
q1_der = diff(q1);
q2_der = diff(q2);
q3_der = diff(q3);

figure;
subplot(3, 1, 1);
plot(t(1:end-1), q1_der, 'LineWidth', 2, Color='b');
title('Joint 1 Angular Velocity $\dot{q_{1}}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$\dot{q_{1}}$','Interpreter','latex');
grid on;
subplot(3, 1, 2);
plot(t(1:end-1), q2_der, 'LineWidth', 2, Color='g');
title('Joint 2 Angular Velocity $\dot{q_{2}}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$\dot{q_{2}}$','Interpreter','latex');
grid on;
subplot(3, 1, 3);
plot(t(1:end-1), q3_der, 'LineWidth', 2, Color='r');
title('Joint 3 Angular Velocity $\dot{q_{3}}(t)$','Interpreter','latex');
xlabel('time (s)');
ylabel('$\dot{q_{3}}$','Interpreter','latex');
grid on;


%% *** KUKA SIMULATION ****

figure;
for t = 1:110:length(t)
    pause(0.1);
    X = [0 0 x1(t) x2(t) x3(t) trax(t)];
    Y = [0 0 y1(t) y2(t) y3(t) tray(t)];
    Z = [0 l0 z1(t) z2(t) z3(t) traz(t)];

    plot3(X, Y, Z, '-x', Color='k', LineWidth=3);
    hold on;
    plot3(trax, tray, traz, '-', Color='r', LineWidth=2);
    grid on;
    hold off;
    title('KUKA Simulation');
    xlabel('x (cm)');
    ylabel('y (cm)');
    zlabel('z (cm)');
end

