clc;
clear;
close all;

R = 0.8;
vd = 1;

kr = 1;
kv = 1;
kw = 1;

rng(10);

x0 = -1 + 2*rand;
y0 = -1 + 2*rand;

while sqrt(x0^2+y0^2) < 0.2
    x0 = -1 + 2*rand;
    y0 = -1 + 2*rand;
end

theta0 = 2*pi*rand;
v0 = 0.5 + rand;

dt = 0.001;
T = 100;

t = 0:dt:T;
N = length(t);

x = zeros(1,N);
y = zeros(1,N);
v = zeros(1,N);
theta = zeros(1,N);

u = zeros(1,N);
omega = zeros(1,N);

x(1) = x0;
y(1) = y0;
v(1) = v0;
theta(1) = theta0;

for i = 1:N-1

    rho = sqrt(x(i)^2+y(i)^2);
    e = rho-R;

    phi = atan2(y(i),x(i));

    q = atan2(sin(theta(i)-phi-pi/2), ...
              cos(theta(i)-phi-pi/2));

    qd = atan(kr*e);

    z = atan2(sin(q-qd),cos(q-qd));

    u(i) = -kv*(v(i)-vd);

    omega(i) = (v(i)/rho)*cos(q) ...
        -(kr*v(i)*sin(q))/(1+kr^2*e^2) ...
        -kw*z;

    x(i+1) = x(i)+dt*v(i)*cos(theta(i));
    y(i+1) = y(i)+dt*v(i)*sin(theta(i));
    v(i+1) = v(i)+dt*u(i);
    theta(i+1) = theta(i)+dt*omega(i);

end

u(N) = -kv*(v(N)-vd);

% UAV trajectory
figure(1);
plot(x,y,'b','LineWidth',1.5);
hold on;

p = linspace(0,2*pi,500);
plot(R*cos(p),R*sin(p),'r--','LineWidth',1.5);
plot(0,0,'ko','MarkerFaceColor','k');

xlabel('x (m)');
ylabel('y (m)');
title('UAV Circular Trajectory');
legend('UAV trajectory','Desired circle','Target');
grid on;
axis equal;

% Control inputs
figure(2);

subplot(2,1,1);
plot(t,u,'b','LineWidth',1.5);
xlabel('Time (s)');
ylabel('u (m/s^2)');
title('Linear Acceleration Control');
grid on;

subplot(2,1,2);
plot(t,omega,'r','LineWidth',1.5);
xlabel('Time (s)');
ylabel('\omega (rad/s)');
title('Angular Velocity Control');
grid on;

% Speed response
figure;
plot(t,v,'b','LineWidth',1.5);
hold on;
yline(vd,'r--','LineWidth',1.5);

xlabel('Time (s)');
ylabel('Speed (m/s)');
title('UAV Speed Response');
legend('Actual speed','Desired speed');
grid on;

fprintf('Initial speed = %.4f m/s\n',v0);
fprintf('Final speed = %.4f m/s\n',v(end));
fprintf('Final radius = %.4f m\n', ...
    sqrt(x(end)^2+y(end)^2));
