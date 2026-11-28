global desiredAngle prevError angle kp ki kd dt integralError
timeHistory = zeros(1, 3000);
angleHistory = zeros(1, 3000);

g = 9.81;
dt = 0.001;
kp = 20;
ki = 0;
kd = 4;

%pendulum 
L = 1;
m = 1;

%rotor
R = 0.02;
M = 0.1;

desiredAngle = 0;
angle = deg2rad(180);
prevError = desiredAngle - angle;
integralError = 0;

angularAcceleration = 0;
omega = 0;

function correction = pid()
    global desiredAngle prevError angle kp ki kd dt integralError

    error = desiredAngle - angle;
    P = kp * error;
    integralError = integralError + (error * dt);
    I = ki * integralError;
    D = kd * ((error - prevError)/dt);
    correction = P + I + D;
    prevError = error;
end

for i = 1:3000
    angularAcceleration = (m*g*(L/2)*sin(angle) + pid()) / ((1/3)*m*L^2 + (1/2)*M*R^2);
    omega = omega + (angularAcceleration * dt);
    angle = angle + (omega * dt);
    fprintf('Angle: %.4f degrees\n', rad2deg(angle));
    timeHistory(i) = i * dt;
    angleHistory(i) = rad2deg(angle);
end

figure;
plot(timeHistory, angleHistory);
xlabel('Time (seconds)');
ylabel('Angle (degrees)');
title('Inverted Pendulum: Angle vs Time');
grid on;
