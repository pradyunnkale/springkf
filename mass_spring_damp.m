% Initialization
m = 1; % Mass in kg
c = 1/20; % Damping constant
% k = 1; % testing
k = 2 * rand(); % Spring constant in N/m
dt = 0.01; % Time step in seconds

x0 = [1, 1]'; % Initial true state
x0_est = [0, 0, 1]'; % Initial Estimate

% Discrete shit
t_arr = 0:dt:60;
x_true = zeros(2, length(t_arr));
x_est = zeros(3, length(t_arr));
y = zeros(1, length(t_arr));

xn_true = x0;
xn_est = x0_est;
t = 0;
i = 1;

spring_t = @(x, u) spring_true([], x, m, c, k);
spring_e = @(x, u) spring_est([], x, u, m, c);

P = diag([1, 1, 1]);
C = [1, 0, 0];
D = 1;

Q = diag([1e-6, 1e-6, 1e-4]);
R = 1/4;

while t <= 60
    un = mvnrnd(zeros(3, 1), Q)';
    wn = sqrt(R) * randn();

    xn1_true = rk4(spring_t, xn_true, [], dt);
    yn = xn1_true(1) + D*wn;

    [xn1_est, P] = ekf(spring_e, xn_est, P, un, yn, C, Q, R, m, c, dt);

    x_true(:, i) = xn1_true;
    x_est(:, i) = xn1_est;
    y(:, i) = yn;

    xn_true = xn1_true;
    xn_est = xn1_est;
    i = i + 1;
    t = t + dt;
end

figure;
hold on;
plot(t_arr, x_true);
plot(t_arr, x_est);
plot(t_arr, linspace(k, k, numel(t_arr)))
% plot(t_arr, y);
hold off;
legend("x_true", "v_true", ...
        "x_est", "v_est", "k_est", ...
        "k_true");

disp("True k "+ k)