
clc;
clear;
close all;

%% System Parameters
V = 1;
k = 0.2;
rd = 10;

%% Initial Conditions
x0 = 13;
y0 = -2;
theta0 = 5*pi/4;

%% Simulation Parameters
dt = 0.01;          %  step size
T = 100;           %  simulation time

t = 0:dt:T;
N = length(t);

%% Initialize Variables
x = zeros(1,N);
y = zeros(1,N);
theta = zeros(1,N);
r = zeros(1,N);
omega = zeros(1,N);
rdot = zeros(1,N);

%% Initial Values
x(1) = x0;
y(1) = y0;
theta(1) = theta0;

%% Euler Integration Loop
for i = 1:N-1

    % Radial distance
    r(i) = sqrt(x(i)^2 + y(i)^2);

    % Radial velocity
    rdot(i) = (V/r(i)) * (x(i)*cos(theta(i)) + y(i)*sin(theta(i)));

    % Switching condition and control law
    if r(i) >= sqrt(rd^2 - 1/k^2)

        omega(i) = k * ( ...
            -V*sqrt(r(i)^2 - (rd^2 - 1/k^2))/r(i) ...
            - rdot(i));

    else

        omega(i) = 0;

    end

    % Forward Euler integration
    x(i+1) = x(i) + dt*V*cos(theta(i));

    y(i+1) = y(i) + dt*V*sin(theta(i));

    theta(i+1) = theta(i) + dt*omega(i);

end



%% Plot UAV Trajectory
figure(1);

plot(x,y,'b','LineWidth',1.8);
hold on;

% Target position
plot(0,0,'ro','MarkerFaceColor','r','MarkerSize',8);

% Desired circular orbit
phi = linspace(0,2*pi,500);

xc = rd*cos(phi);
yc = rd*sin(phi);

plot(xc,yc,'r--','LineWidth',1.5);

xlabel('x (m)');
ylabel('y (m)');

title('UAV Trajectory Using Euler Integration');

legend('UAV Trajectory','Target','Desired Orbit');

grid on;
axis equal;

%% Plot Radial Distance
figure(2);

plot(t,r,'b','LineWidth',1.8);
hold on;

yline(rd,'r--','LineWidth',1.5);

xlabel('Time (s)');
ylabel('Radial Distance (m)');

title('Radial Distance Versus Time');

legend('r(t)','Desired Radius');

grid on;


